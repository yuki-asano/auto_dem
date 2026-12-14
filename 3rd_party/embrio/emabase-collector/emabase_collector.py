#!/usr/bin/env python3
"""emabase collector: watches result folders on an instrument PC and uploads new files to emabase.

One file, standard library only, Python 3.8+, so it runs on whatever Python the instrument PC has.
It never writes to, moves or deletes anything in a watched folder. Protocol: emabase-data-api.md.
"""

import argparse
import datetime
import fnmatch
import hashlib
import json
import os
import re
import socket
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple

VERSION = "1"
HASH_CHUNK = 1024 * 1024
DEFAULTS = {
    "poll_seconds": 30,
    "settle_seconds": 60,
    "max_attempts": 8,
    "chunk_bytes": 16 * 1024 * 1024,
    "request_timeout_seconds": 1800,
}


class ConfigError(Exception):
    """The config or state file cannot be used; nothing is uploaded until a person fixes it."""


class Rejected(Exception):
    """The server refused the request for a reason retrying will not change."""


class Unreachable(Exception):
    """The server could not be reached or is temporarily unable to store; retried, then reported."""


def log(message: str) -> None:
    print("%s %s" % (datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), message), flush=True)


# --- config and state --------------------------------------------------------


def load_config(path: str) -> Dict[str, Any]:
    try:
        with open(path, encoding="utf-8") as f:
            config = json.load(f)
    except (OSError, ValueError) as e:
        raise ConfigError("cannot read config %s: %s" % (path, e))
    base = os.path.dirname(os.path.abspath(path))
    for key in ("api", "token_file", "collector_id", "state_dir", "watches"):
        if not config.get(key):
            raise ConfigError("config %s has no %r" % (path, key))
    for key, value in DEFAULTS.items():
        config.setdefault(key, value)
    config["api"] = config["api"].rstrip("/")
    for key in ("token_file", "state_dir"):
        config[key] = os.path.join(base, config[key])
    since = config.get("modified_since")
    if since is None:
        config["modified_since"] = None
    else:
        try:
            config["modified_since"] = datetime.datetime.fromisoformat(since).timestamp()
        except (TypeError, ValueError):
            raise ConfigError("modified_since %r is not an ISO 8601 date or date and time" % (since,))
    for watch in config["watches"]:
        for key in ("instrument", "mode", "folder"):
            if not watch.get(key):
                raise ConfigError("a watch in %s has no %r" % (path, key))
        if watch["mode"] not in ("file", "stem", "folder"):
            raise ConfigError("watch mode %r is not file / stem / folder" % watch["mode"])
        if watch["mode"] == "stem":
            try:
                pattern = re.compile(watch.get("stem_regex") or "")
            except re.error as e:
                raise ConfigError("stem_regex of %s is invalid: %s" % (watch["folder"], e))
            if "stem" not in pattern.groupindex:
                raise ConfigError("stem_regex of %s needs a (?P<stem>...) group" % watch["folder"])
        watch.setdefault("patterns", ["*"])
        watch.setdefault("exclude", [])
    return config


class State:
    """What was already sent, so a restart neither re-reads 13 GB nor re-sends it."""

    def __init__(self, directory: str):
        self.directory = directory
        self.path = os.path.join(directory, "state.json")
        self.failed_log = os.path.join(directory, "failed.log")
        os.makedirs(directory, exist_ok=True)
        self.data = {"hashes": {}, "items": {}}  # type: Dict[str, Dict[str, Any]]
        if os.path.exists(self.path):
            try:
                with open(self.path, encoding="utf-8") as f:
                    self.data = json.load(f)
                self.data["hashes"], self.data["items"]
            except (OSError, ValueError, KeyError) as e:
                # Starting over silently would re-upload everything or hide what failed.
                raise ConfigError("state file %s is unreadable (%s); fix or remove it by hand" % (self.path, e))

    def save(self) -> None:
        temporary = self.path + ".tmp"
        with open(temporary, "w", encoding="utf-8") as f:
            json.dump(self.data, f)
        os.replace(temporary, self.path)

    def record_failure(self, key: str, error: str) -> None:
        with open(self.failed_log, "a", encoding="utf-8") as f:
            f.write("%s\t%s\t%s\n" % (datetime.datetime.now().isoformat(timespec="seconds"), key, error))


# --- HTTP --------------------------------------------------------------------


class Api:
    def __init__(self, config: Dict[str, Any], sleep: Callable[[float], None] = time.sleep):
        self._base = config["api"]
        self._token_file = config["token_file"]
        self._timeout = config["request_timeout_seconds"]
        self._max_attempts = int(config["max_attempts"])
        self._sleep = sleep

    def _token(self) -> str:
        try:
            with open(self._token_file, encoding="utf-8") as f:
                token = f.read().strip()
        except OSError as e:
            raise ConfigError("cannot read the token file %s: %s" % (self._token_file, e))
        if not token:
            raise ConfigError("the token file %s is empty" % self._token_file)
        return token

    def call(self, method: str, path: str, body: Any = None, raw: Optional[bytes] = None) -> Tuple[int, Any]:
        """One request with bounded retries. Returns (status, parsed JSON) for 2xx and 409."""
        headers = {"Authorization": "Bearer " + self._token()}
        data = raw
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        elif raw is not None:
            headers["Content-Type"] = "application/octet-stream"
        last = ""
        for attempt in range(self._max_attempts):
            if attempt:
                self._sleep(min(2 ** attempt, 60))
            request = urllib.request.Request(self._base + path, data=data, method=method, headers=headers)
            try:
                with urllib.request.urlopen(request, timeout=self._timeout) as response:
                    return response.status, json.loads(response.read().decode("utf-8") or "null")
            except urllib.error.HTTPError as e:
                text = e.read().decode("utf-8", "replace")
                if e.code == 409:
                    return 409, json.loads(text or "null")
                if e.code in (401, 403):
                    raise ConfigError("the server rejected the ingest token (%d)" % e.code)
                if e.code < 500:
                    raise Rejected("%s %s -> %d %s" % (method, path, e.code, text[:300]))
                last = "%s %s -> %d %s" % (method, path, e.code, text[:300])
            except (urllib.error.URLError, socket.timeout, ConnectionError) as e:
                last = "%s %s -> %s" % (method, path, e)
        raise Unreachable("%s (gave up after %d attempts)" % (last, self._max_attempts))


# --- scanning ----------------------------------------------------------------


def signature(path: str) -> List[int]:
    stat = os.stat(path)
    return [stat.st_size, stat.st_mtime_ns]


def matches(name: str, patterns: List[str]) -> bool:
    return any(fnmatch.fnmatch(name, pattern) for pattern in patterns)


def wanted(name: str, watch: Dict[str, Any]) -> bool:
    return matches(name, watch["patterns"]) and not matches(name, watch["exclude"])


def sha256_of(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(HASH_CHUNK)
            if not chunk:
                return digest.hexdigest()
            digest.update(chunk)


def iso_mtime(path: str) -> str:
    stamp = datetime.datetime.fromtimestamp(os.stat(path).st_mtime, datetime.timezone.utc)
    return stamp.isoformat()


class Collector:
    def __init__(self, config: Dict[str, Any], state: State, api: Api, now: Callable[[], float] = time.time):
        self.config = config
        self.state = state
        self.api = api
        self._now = now
        # Signatures seen on the previous pass: a file must hold still across two passes.
        self._seen = {}  # type: Dict[str, List[int]]
        self.last_error = ""

    # A unit is one file (file mode) or one group of files (stem / folder mode).
    def units(self) -> Iterator[Tuple[str, Dict[str, Any], Dict[str, str]]]:
        """(key, watch, {relative path: absolute path}) for everything currently present."""
        for watch in self.config["watches"]:
            folder = watch["folder"]
            if not os.path.isdir(folder):
                raise Unreachable("watched folder %s does not exist" % folder)
            if watch["mode"] == "file":
                for name in sorted(os.listdir(folder)):
                    path = os.path.join(folder, name)
                    if os.path.isfile(path) and wanted(name, watch):
                        yield path, watch, {name: path}
            elif watch["mode"] == "stem":
                pattern = re.compile(watch["stem_regex"])
                groups = {}  # type: Dict[str, Dict[str, str]]
                for name in sorted(os.listdir(folder)):
                    path = os.path.join(folder, name)
                    found = pattern.match(name)
                    if os.path.isfile(path) and wanted(name, watch) and found:
                        groups.setdefault(found.group("stem"), {})[name] = path
                for stem, members in sorted(groups.items()):
                    yield os.path.join(folder, stem), watch, members
            else:
                for name in sorted(os.listdir(folder)):
                    root = os.path.join(folder, name)
                    if not os.path.isdir(root) or not wanted(name, watch):
                        continue
                    members = {}
                    for directory, _, files in os.walk(root):
                        for file_name in files:
                            path = os.path.join(directory, file_name)
                            members[os.path.relpath(path, root).replace(os.sep, "/")] = path
                    marker = watch.get("marker")
                    # Without its marker file the acquisition is still being written.
                    if members and (not marker or marker in members):
                        yield root, watch, members

    def _predates_cutoff(self, members: Dict[str, str]) -> bool:
        """True if every member was last modified before modified_since."""
        cutoff = self.config["modified_since"]
        if cutoff is None:
            return False
        try:
            return all(os.stat(path).st_mtime < cutoff for path in members.values())
        except OSError:
            # A member vanished mid-scan; _settled treats the unit as still being written.
            return False

    def _settled(self, members: Dict[str, str], once: bool) -> Optional[Dict[str, List[int]]]:
        """Signatures of every member if none changed since the last pass and all are old enough."""
        current = {}
        settled = True
        for relative, path in members.items():
            try:
                current[relative] = signature(path)
            except OSError:
                return None
            age = self._now() - current[relative][1] / 1e9
            if age < self.config["settle_seconds"] or (not once and self._seen.get(path) != current[relative]):
                settled = False
            self._seen[path] = current[relative]
        return current if settled else None

    def _hash(self, path: str, sig: List[int]) -> str:
        cached = self.state.data["hashes"].get(path)
        if cached and cached["signature"] == sig:
            return cached["sha256"]
        digest = sha256_of(path)
        self.state.data["hashes"][path] = {"signature": sig, "sha256": digest}
        self.state.save()
        return digest

    def _send_bytes(self, path: str, digest: str, size: int) -> None:
        status, body = self.api.call("POST", "/api/data/ingest/uploads", {"sha256": digest, "size": size})
        if body["state"] == "exists":
            return
        upload_id, offset = body["upload_id"], body["offset"]
        with open(path, "rb") as f:
            while offset < size:
                f.seek(offset)
                chunk = f.read(self.config["chunk_bytes"])
                if not chunk:
                    raise Rejected("%s shrank while it was being sent" % path)
                status, body = self.api.call(
                    "PUT", "/api/data/ingest/uploads/%s?offset=%d" % (upload_id, offset), raw=chunk
                )
                # 409 names the offset the server really holds; continue from there.
                offset = body["detail"]["offset"] if status == 409 else body["offset"]
        status, body = self.api.call("POST", "/api/data/ingest/uploads/%s/complete" % upload_id)
        if status == 409:
            raise Rejected("upload of %s was closed by another sender: %s" % (path, body))

    def _send_file(self, watch: Dict[str, Any], path: str, sig: List[int], relative: str, bundle_id: Optional[str]) -> None:
        digest = self._hash(path, sig)
        self._send_bytes(path, digest, sig[0])
        status, body = self.api.call(
            "POST",
            "/api/data/ingest/artifacts",
            {
                "sha256": digest,
                "size": sig[0],
                "original_path": path,
                "relative_path": relative,
                "bundle_id": bundle_id,
                "instrument_key": watch["instrument"],
                "collector_id": self.config["collector_id"],
                "acquired_at": iso_mtime(path),
            },
        )
        if status == 409:
            raise Rejected("registering %s was refused: %s" % (path, body))

    def _send_unit(self, key: str, watch: Dict[str, Any], members: Dict[str, str], sigs: Dict[str, List[int]]) -> None:
        if watch["mode"] == "file":
            (relative, path), = members.items()
            self._send_file(watch, path, sigs[relative], "", None)
            return
        manifest = [
            {"relative_path": relative, "sha256": self._hash(path, sigs[relative]), "size": sigs[relative][0]}
            for relative, path in sorted(members.items())
        ]
        status, body = self.api.call(
            "POST",
            "/api/data/ingest/bundles",
            {
                "collector_id": self.config["collector_id"],
                "root_path": key,
                "instrument_key": watch["instrument"],
                "files": manifest,
            },
        )
        if status == 409:
            raise Rejected("declaring bundle %s was refused: %s" % (key, body))
        for relative in body["missing"]:
            self._send_file(watch, members[relative], sigs[relative], relative, body["bundle_id"])
        status, sealed = self.api.call("POST", "/api/data/ingest/bundles/%s/seal" % body["bundle_id"])
        if status == 409:
            raise Rejected("sealing bundle %s was refused: %s" % (key, sealed))

    def run_once(self, once: bool = False, retry_failed: bool = False) -> Tuple[int, int]:
        """One pass over every watch. Returns (pending, failed)."""
        items = self.state.data["items"]
        pending = failed = 0
        for key, watch, members in self.units():
            if self._predates_cutoff(members):
                continue
            sigs = self._settled(members, once)
            if sigs is None:
                pending += 1
                continue
            item = items.get(key, {})
            unchanged = item.get("signatures") == sigs
            if unchanged and item.get("status") == "done":
                continue
            attempts = item.get("attempts", 0) if unchanged else 0
            if unchanged and item.get("status") == "failed" and attempts >= self.config["max_attempts"] and not retry_failed:
                failed += 1
                continue
            try:
                self._send_unit(key, watch, members, sigs)
            except (Rejected, Unreachable, OSError) as e:
                self.last_error = "%s: %s" % (key, e)
                log("FAILED " + self.last_error)
                items[key] = {"signatures": sigs, "status": "failed", "attempts": attempts + 1, "error": str(e)}
                self.state.record_failure(key, str(e))
                self.state.save()
                failed += 1
                continue
            items[key] = {"signatures": sigs, "status": "done"}
            self.state.save()
            log("sent %s (%d file%s)" % (key, len(members), "" if len(members) == 1 else "s"))
        return pending, failed

    def heartbeat(self, pending: int, failed: int) -> None:
        self.api.call(
            "POST",
            "/api/data/ingest/collectors/%s/heartbeat" % urllib.parse.quote(self.config["collector_id"], safe=""),
            {"pending": pending, "failed": failed, "last_error": self.last_error if failed else "", "version": VERSION},
        )


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--config", required=True)
    parser.add_argument("--once", action="store_true", help="one pass, then exit non-zero if anything failed")
    parser.add_argument("--retry-failed", action="store_true", help="try again items that used up their attempts")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        collector = Collector(config, State(config["state_dir"]), Api(config))
    except ConfigError as e:
        log("ERROR " + str(e))
        return 2

    while True:
        try:
            pending, failed = collector.run_once(once=args.once, retry_failed=args.retry_failed)
            collector.heartbeat(pending, failed)
        except ConfigError as e:
            log("ERROR " + str(e))
            return 2
        except (Unreachable, Rejected) as e:
            log("ERROR " + str(e))
            pending, failed = 0, 1
        if args.once:
            return 1 if failed else 0
        time.sleep(config["poll_seconds"])


if __name__ == "__main__":
    sys.exit(main())
