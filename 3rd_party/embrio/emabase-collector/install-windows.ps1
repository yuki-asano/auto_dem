# Installs a private Python next to the collector and registers it as a resident scheduled task (SYSTEM, at boot).
# Run from an elevated PowerShell in this folder, after config.json and token.txt are in place:
#   powershell -ExecutionPolicy Bypass -File install-windows.ps1 [-Python C:\path\to\python.exe] [-Uninstall]

param(
    [string]$Python = "",
    [string]$TaskName = "emabase-collector",
    [switch]$Uninstall
)

$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$collector = Join-Path $here "emabase_collector.py"
$config = Join-Path $here "config.json"
$log = Join-Path $here "collector.log"

# The embeddable package needs no installer, admin rights or PATH change, and the collector uses the stdlib only.
# 3.12 is the minor version the collector's tests run on; hashes checked against python.org's sigstore signatures.
$PythonVersion = "3.12.10"
$PythonSha256 = @{
    amd64 = "4acbed6dd1c744b0376e3b1cf57ce906f9dc9e95e68824584c8099a63025a3c3"
    arm64 = "3065efc3d382d1cda66757ac71ade11904fa6e350f5a97eb74811acd71ba5532"
    win32 = "084b9eb24cb848605c895d05b738fbc2572efc8b4c18c415a824065864a2b853"
}

function Assert-Admin {
    $me = New-Object Security.Principal.WindowsPrincipal([Security.Principal.WindowsIdentity]::GetCurrent())
    if (-not $me.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
        throw "Run this from an elevated PowerShell (Run as administrator)."
    }
}

function Stop-Collector {
    if (Get-ScheduledTask -TaskName $TaskName -ErrorAction SilentlyContinue) {
        Stop-ScheduledTask -TaskName $TaskName
    }
    # Stopping the task ends cmd.exe; python.exe may outlive it, and two collectors must not share one state_dir.
    Get-CimInstance Win32_Process -Filter "Name like 'python%.exe'" |
        Where-Object { $_.CommandLine -and $_.CommandLine.Contains($collector) } |
        ForEach-Object { Stop-Process -Id $_.ProcessId -Force }
}

function Get-PythonArch {
    $arch = if ($env:PROCESSOR_ARCHITEW6432) { $env:PROCESSOR_ARCHITEW6432 } else { $env:PROCESSOR_ARCHITECTURE }
    switch ($arch) {
        "AMD64" { return "amd64" }
        "ARM64" { return "arm64" }
        "x86" { return "win32" }
        default { throw "Unsupported processor architecture: $arch" }
    }
}

function Install-Python([string]$target) {
    $arch = Get-PythonArch
    $name = "python-$PythonVersion-embed-$arch.zip"
    $zip = Join-Path $here $name
    if (-not (Test-Path $zip)) {
        $url = "https://www.python.org/ftp/python/$PythonVersion/$name"
        Write-Host "Downloading $url"
        [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
        $ProgressPreference = "SilentlyContinue"
        try {
            Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $zip
        } catch {
            Remove-Item $zip -Force -ErrorAction SilentlyContinue
            throw "Cannot download $url ($($_.Exception.Message)). Without internet, copy $name into $here and run again."
        }
    }
    $hash = (Get-FileHash -Algorithm SHA256 -Path $zip).Hash.ToLower()
    if ($hash -ne $PythonSha256[$arch]) {
        throw "$name has SHA-256 $hash, expected $($PythonSha256[$arch]). Delete it and run again."
    }
    $partial = "$target.partial"
    if (Test-Path $partial) { Remove-Item $partial -Recurse -Force }
    Expand-Archive -Path $zip -DestinationPath $partial
    Rename-Item -Path $partial -NewName (Split-Path -Leaf $target)
    Write-Host "Installed Python $PythonVersion ($arch) in $target"
}

Assert-Admin

if ($Uninstall) {
    Stop-Collector
    if (Get-ScheduledTask -TaskName $TaskName -ErrorAction SilentlyContinue) {
        Unregister-ScheduledTask -TaskName $TaskName -Confirm:$false
        Write-Host "Removed scheduled task '$TaskName'. The Python, state and log in $here are left as they are."
    } else {
        Write-Host "No scheduled task '$TaskName' is registered."
    }
    return
}

foreach ($required in $collector, $config) {
    if (-not (Test-Path $required)) { throw "$required is missing" }
}
# The collector treats a missing folder as temporarily unreachable and keeps waiting; at install it is a typo.
foreach ($watch in (Get-Content -Raw -Encoding UTF8 $config | ConvertFrom-Json).watches) {
    if (-not (Test-Path -PathType Container $watch.folder)) { throw "Watched folder $($watch.folder) does not exist." }
}

if (-not $Python) {
    $Python = Join-Path $here "python\python.exe"
    if (-not (Test-Path $Python)) { Install-Python (Join-Path $here "python") }
}
# Runs it rather than locating it: "python" on a fresh Windows is a Store alias that only opens the Store.
& $Python -c "import sys; sys.exit(0 if sys.version_info >= (3, 8) else 1)"
if ($LASTEXITCODE -ne 0) { throw "$Python is not a working Python 3.8 or later." }

Stop-Collector

# -X utf8: cmd's redirect gives Python the ANSI code page, on which some file names in the log cannot be encoded.
$pythonArgs = "-X utf8 `"$collector`" --config `"$config`""

# --retry-failed: running this again is how a fixed cause gets its failed items sent, with no second collector alongside.
Write-Host "One pass to check the config, the token and the connection (the first pass sends what is already there)..."
& $Python -X utf8 $collector --config $config --once --retry-failed
switch ($LASTEXITCODE) {
    0 { }
    2 { throw "The collector stopped on a config, token or state error (see above). Fix it and run this again." }
    default { Write-Warning "Some files could not be sent (see above and state\failed.log). The resident task keeps retrying them." }
}

# /s makes cmd strip exactly the outer quotes, so the quoted paths inside survive.
$action = New-ScheduledTaskAction -Execute "cmd.exe" -WorkingDirectory $here `
    -Argument "/s /c `"`"$Python`" $pythonArgs >> `"$log`" 2>&1`""
# The repeating trigger restarts a collector that died; while one runs, IgnoreNew skips the new start.
$triggers = @(
    (New-ScheduledTaskTrigger -AtStartup),
    (New-ScheduledTaskTrigger -Once -At (Get-Date).AddMinutes(1) -RepetitionInterval (New-TimeSpan -Minutes 5))
)
$settings = New-ScheduledTaskSettingsSet -MultipleInstances IgnoreNew -ExecutionTimeLimit ([TimeSpan]::Zero) `
    -StartWhenAvailable -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries
$principal = New-ScheduledTaskPrincipal -UserId "SYSTEM" -LogonType ServiceAccount -RunLevel Highest

Register-ScheduledTask -TaskName $TaskName -Action $action -Trigger $triggers -Settings $settings `
    -Principal $principal -Force | Out-Null
Start-ScheduledTask -TaskName $TaskName
Start-Sleep -Seconds 5
$state = (Get-ScheduledTask -TaskName $TaskName).State
if ($state -ne "Running") {
    if (Test-Path $log) { Get-Content $log -Tail 20 }
    throw "Scheduled task '$TaskName' is $state, not Running. See $log."
}
Write-Host "Scheduled task '$TaskName' is running. Log: $log"
