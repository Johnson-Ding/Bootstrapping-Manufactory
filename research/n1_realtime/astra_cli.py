"""Isolated gpt-6.3-astra JSON CLI for continuous goals. No local action fallback."""

import hashlib
import json
import os
import queue
import subprocess
import tempfile
import threading
import time
from pathlib import Path

CLEANED = queue.SimpleQueue()


def reap(proc, tmp, started, identity):
    mark = time.monotonic()
    try:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        proc.stdout.close()
        if not proc.stdin.closed:
            proc.stdin.close()
    finally:
        tmp.cleanup()
        CLEANED.put(
            dict(
                call_id=identity,
                cleanup_s=time.monotonic() - mark,
                closed_s=time.monotonic() - started,
            )
        )


def log_cleanup(note):
    while True:
        try:
            event = CLEANED.get_nowait()
        except queue.Empty:
            return
        note("policy_cleanup", **event)


MODEL = "gpt-6.3-astra"


def request(prompt, schema, notify, cancel):
    before = time.monotonic()
    tmp = tempfile.TemporaryDirectory()
    proc = None
    try:
        directory = tmp.name
        path = Path(directory) / "choice.json"
        path.write_text(json.dumps(schema))
        args = [
            "codex",
            "exec",
            "--ignore-user-config",
            "--ephemeral",
            "--skip-git-repo-check",
            "-s",
            "read-only",
            "-m",
            MODEL,
            "-c",
            'model_reasoning_effort="medium"',
            "-c",
            'web_search="disabled"',
            "--output-schema",
            str(path),
            "--json",
        ]
        for feature in (
            "shell_tool",
            "multi_agent",
            "plugins",
            "apps",
            "memories",
            "browser_use",
            "in_app_browser",
            "js_repl",
        ):
            args.extend(["--disable", feature])
        env = {
            k: os.environ[k]
            for k in (
                "HOME",
                "PATH",
                "LANG",
                "TMPDIR",
                "CODEX_HOME",
                "HTTPS_PROXY",
                "HTTP_PROXY",
                "ALL_PROXY",
                "NO_PROXY",
                "https_proxy",
                "http_proxy",
                "all_proxy",
                "no_proxy",
                "SSL_CERT_FILE",
            )
            if k in os.environ
        }
        # Use the OS proxy settings when CLI network defaults differ.
        from urllib.request import getproxies

        for key, value in getproxies().items():
            if key in ("http", "https") and value.startswith("http://127.0.0.1:"):
                env.setdefault(key.upper() + "_PROXY", value)
        log = dict(
            call_id=time.monotonic_ns(),
            requested_model=MODEL,
            packet_sha=hashlib.sha256(prompt.encode()).hexdigest(),
            input=prompt,
        )
        try:
            import select

            log["launch_at_s"] = time.monotonic() - before
            proc = subprocess.Popen(
                args + ["-"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                cwd=directory,
                env=env,
            )
            log["spawned_at_s"] = time.monotonic() - before
            proc.stdin.write(prompt.encode())
            proc.stdin.close()
            notify("cli_written")
            events = []
            buf = b""
            while not events or events[-1]["type"] != "turn.completed":
                if cancel.is_set():
                    raise InterruptedError
                if time.monotonic() - before > 55:
                    raise TimeoutError
                if not select.select([proc.stdout], [], [], 0.1)[0]:
                    continue
                block = os.read(proc.stdout.fileno(), 65536)
                if not block:
                    raise RuntimeError("CLI ended before completion")
                buf += block
                *lines, buf = buf.split(b"\n")
                for data in lines:
                    event = json.loads(data)
                    if event["type"] == "turn.started":
                        notify("turn_started")
                    events.append(event)
                if any(x["type"] == "turn.failed" for x in events):
                    raise RuntimeError("model unavailable")
                for event in events:
                    if event.get("item", {}).get(
                        "type"
                    ) == "agent_message" and event.get("item", {}).get("text"):
                        log.setdefault("first_message_s", time.monotonic() - before)
            log["turn_completed_s"] = time.monotonic() - before
            if any(
                x.get("item", {}).get("type")
                not in (None, "agent_message", "reasoning")
                for x in events
            ):
                raise RuntimeError("non-message output")
            reply = [
                x["item"]["text"]
                for x in events
                if x["type"] == "item.completed"
                and x["item"]["type"] == "agent_message"
            ][-1]
            action = json.loads(reply)
            log.update(raw=reply)
            log.update(
                source="codex_exec",
                output=action,
                thread=events[0]["thread_id"],
                usage=events[-1].get("usage"),
            )
        except (
            subprocess.SubprocessError,
            ValueError,
            RuntimeError,
            KeyError,
            IndexError,
            AssertionError,
            OSError,
        ) as exc:
            log.update(source="unavailable", output=None, error=type(exc).__name__)
        log["elapsed_s"] = time.monotonic() - before
        return log
    finally:
        if proc is None:
            tmp.cleanup()
        else:
            threading.Thread(
                target=reap, args=(proc, tmp, before, log["call_id"]), daemon=False
            ).start()
