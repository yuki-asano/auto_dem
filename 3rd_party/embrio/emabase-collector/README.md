# 測定結果の自動収集（誘電率計 PC 用）

誘電率計 PC（Windows。ShockLine と `dielectric_calculator_server.py` を動かす PC）に書き出された結果 CSV を、
Manager PC の emabase（embrio 側のデータ置き場）へ自動で送る常駐スクリプトです。auto_dem を動かしている
操作 PC とは別の PC に結果が溜まるため、その PC の **Windows 側**に入れて使います（WSL ではなく）。

- 見張っているフォルダには**書き込まない・動かさない・消さない**（送った記録はこのフォルダの `state\` に残す）
- 結果 CSV は 1 ファイルずつ、書き終わってから送る（最後の更新から `settle_seconds` 秒経ち、2 回の見回りで
  変わらないこと）。計測のたびに行が追記されたファイルは、変わった中身をもう一度送る
- Manager PC が落ちていても、送れなかった分は残しておき、つながったら送る

| ファイル | 内容 |
| --- | --- |
| `install-windows.ps1` | Python を入れ、常駐タスクとして登録する |
| `emabase_collector.py` | 収集の本体（Python 3.8 以上・標準ライブラリのみ） |
| `config.example.json` | 設定例。`config.json` に写して使う |

## 用意するもの

- Windows 10 以降と、管理者として PowerShell を開ける権限
- Manager PC の取り込みトークン（Manager PC の `data/shiomilab/emabase-ingest-token` の中身）
- 結果 CSV の保存先フォルダ（`/start` の `file_path`、または euslisp の `:file-path` に渡しているパスのフォルダ）

**Python は入っていなくてかまいません。** `install-windows.ps1` が python.org の埋め込み版（3.12.10）を
このフォルダの `python\` に入れます。PC に入っている Python・PATH・WSL には触りません。

## 入れ方

1. このフォルダ（`emabase-collector`）を誘電率計 PC の `C:\emabase-collector` へコピーする
2. `config.example.json` を `config.json` という名前で写し、次の 2 か所を直す（メモ帳で可。`\` は `\\` と書く）
   - `api`: Manager PC の IP アドレスとポート 5611（例 `http://<manager-pc-ip>:5611`）
   - `watches[0].folder`: 結果 CSV の保存先フォルダ（例 `C:\\path\\to\\auto_dem`）
3. 取り込みトークンを `token.txt` として同じフォルダに保存する（1 行だけ）
4. スタートメニューで PowerShell を右クリック →「管理者として実行」し、次を打つ

   ```powershell
   cd C:\emabase-collector
   powershell -ExecutionPolicy Bypass -File .\install-windows.ps1
   ```

`install-windows.ps1` がすること:

1. 設定ファイルと、見張るフォルダがあるかを確かめる
2. `python\` が無ければ埋め込み版をダウンロードし、SHA-256 を確かめてから展開する
3. 動いている collector があれば止め、1 回だけ送ってみる（設定・トークン・接続の確認。フォルダに既にある結果と、
   前に送れずに止まっていたものもここで送る）
4. タスクスケジューラに `emabase-collector` を登録して起動する。PC の起動時に SYSTEM として動き出し
   （ログオン不要）、止まっていれば 5 分以内に起こし直す

最後に `Scheduled task 'emabase-collector' is running.` と出れば完了です。

**入れ終わったら**: `python-3.12.10-embed-amd64.zip` は消してかまいません（`python\` に展開済みで、入れ直すときも
`python\` があれば使いません）。ほかは消さないでください。`token.txt` は送るたびに読み直すので、消すと止まります。
`state\` は送った記録で、消すとフォルダの中身を最初から送り直します。トークンを消すのは、USB などで持ち込んだ
キットの写しのほうです。

### ネットに出られない PC

別の PC で <https://www.python.org/ftp/python/3.12.10/python-3.12.10-embed-amd64.zip> を落とし、
`C:\emabase-collector` に置いてから手順 4 を実行してください（ダウンロードの代わりにそれを使います）。

### 既にある Python を使う場合

```powershell
powershell -ExecutionPolicy Bypass -File .\install-windows.ps1 -Python C:\path\to\python.exe
```

## 動いているかの確認

```powershell
Get-ScheduledTask emabase-collector                    # State が Running
Get-Content C:\emabase-collector\collector.log -Tail 20 # 送った記録（sent ...）とエラー
```

embrio 側の画面（データ → 収集の状態）にも、この PC（`dem-pc`）の最終報告・待ち・失敗の数が出ます。

## 設定を変えた・止めたいとき

- `config.json` や `token.txt` を直したら、手順 4 のコマンドをもう一度実行する（動いているものを止めて登録し直す）
- 外すとき: `powershell -ExecutionPolicy Bypass -File .\install-windows.ps1 -Uninstall`
  （タスクを消して止めるだけで、`python\`・送った記録・ログは残る。不要ならフォルダごと消してよい）

### 見張るフォルダを変えるとき

1. `config.json` の `folder` を新しいフォルダに直す（`\` は `\\` と書く。フォルダが無いと手順 4 が止まる）
2. 手順 4 のコマンドをもう一度実行する（動いている collector を止め、新しいフォルダで 1 回送ってから登録し直す）

- **新しいフォルダに既にある結果は、最初の 1 回ですべて送ります。**中身が既に embrio 側にあるファイルは転送を省きますが、
  新しい場所のファイルとして別に記録されます（同じ結果を別のフォルダへ移すと 2 件に見える）
- 前のフォルダの送った記録は `state\` に残りますが、害はありません。前のフォルダはもう見ません

## うまくいかないとき

| 症状 | 原因と対処 |
| --- | --- |
| `Run this from an elevated PowerShell` | 管理者として開いた PowerShell で実行する |
| `Watched folder ... does not exist` | `config.json` の `folder` の綴り。`\` を `\\` と書いているか |
| `Cannot download ...` | ネットに出られない。上の「ネットに出られない PC」の手順で zip を置く |
| `... has SHA-256 ..., expected ...` | zip が壊れている・別物。その zip を消してもう一度実行する |
| `The collector stopped on a config, token or state error` | 直前に出たメッセージを見る。`401` ならトークンが違う |
| `Some files could not be sent` | Manager PC に届かない（電源・IP・ポート 5611）。常駐後も繰り返し送り直すので、直れば自然に送られる |
| ログに `FAILED` が出る | 送り直しの回数を使い切って止まったもの。理由は `state\failed.log`。原因を直してから手順 4 をもう一度実行すると送り直す |

## 制約

- **ノート PC がスリープしている間は送りません。** 起きたら続きから送ります

- **SYSTEM として動くため、ネットワークドライブ（`Z:` など、ユーザーが割り当てたもの）は見えません。**
  `folder` にはこの PC のローカルのフォルダを指定してください
- 送受の取り決めは embrio 側にあり（`emabase_collector.py` もそちらが正本）、このフォルダはその写しです
- `collector.log` は追記だけされます。大きくなったら、タスクを止めて（`-Uninstall`）消し、手順 4 で入れ直してください
- 認証は取り込みトークンだけです。ラボ内 LAN での利用を前提としています
