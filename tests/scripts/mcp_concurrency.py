"""Linux stdio regression tests using temporary Studio and GPU stand-ins."""
import base64
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

WORKER = '''#!/usr/bin/env python3
import json, sys, time
for line in sys.stdin:
    req = json.loads(line)
    if "id" not in req:
        continue
    prompt = req["params"].get("arguments", {}).get("prompt")
    if prompt == "hang":
        time.sleep(30)
    if prompt == "exit":
        sys.exit(1)
    result = {"structuredContent": {"frames": 30, "csv": "mock.csv", "npz": "mock.npz"}} if prompt else {"gpu": "mock", "residentBytes": 123}
    print(json.dumps({"jsonrpc":"2.0", "id":req["id"], "result":result}), flush=True)
'''


def run(process, folder, env):
    def send(i, method, **params):
        req = dict(jsonrpc="2.0", method=method, params=params)
        if i is not None:
            req["id"] = i
        print(json.dumps(req), file=process.stdin, flush=True)

    def receive(i):
        msg = json.loads(process.stdout.readline())
        assert msg.get("id") == i, msg
        return msg.get("result", msg)

    def call(i, tool, **args):
        send(i, "tools/call", name="avatelier_" + tool, arguments=args)

    def wait_file():
        for _ in range(200):
            if inbox.exists():
                return inbox.read_text().split()
            time.sleep(.01)
        raise AssertionError("Studio request missing")

    send(1, "initialize")
    receive(1)
    inbox = folder / "gravity.request"
    inbox.write_text("previous")
    call(2, "simulate_gravity")
    assert receive(2)["_meta"]["retryable"] and inbox.read_text() == "previous"
    inbox.unlink()
    call(3, "simulate_gravity")
    wait_file()
    # A second server shares the same Studio directory but cannot replace the request.
    original = inbox.read_bytes()
    with subprocess.Popen(process.args, cwd=folder, env=env, stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, text=True) as other:
        for request_id, method, params in [(1, "initialize", {}), (2, "tools/call", {"name": "avatelier_get_character"})]:
            print(json.dumps(dict(jsonrpc="2.0", id=request_id, method=method, params=params)),
                  file=other.stdin, flush=True)
            response = json.loads(other.stdout.readline())
        assert response["result"]["_meta"]["retryable"]
        assert inbox.read_bytes() == original
    send(4, "tools/call", name="avatelier_kimodo_generate", arguments={"prompt": "hang"},
         _meta={"progressToken": "test"})
    assert receive(None)["params"]["progressToken"] == "test"
    assert receive(None)["params"]["progress"] == 2
    call("unknown", "missing")
    send(5, "ping")
    assert receive("unknown")["error"]["code"] == -32602
    assert receive(5) == {}
    call(6, "status")
    assert receive(6)["structuredContent"]["outstanding"] == 2
    call("queued", "simulate_gravity", action="reset")
    for i in ("queued", 3, 4):
        send(None, "notifications/cancelled", requestId=i)
    call(7, "kimodo_warmup")
    assert receive(7)["structuredContent"]["gpu"] == "mock"
    call("check", "status")
    assert receive("check")["structuredContent"]["gpu"] == "mock"
    for _ in range(100):
        if not inbox.exists():
            break
        time.sleep(.01)
    assert not inbox.exists()
    for i, prompt in enumerate(("hang", "exit", "walk"), 8):
        call(i, "kimodo_generate", prompt=prompt)
        result = receive(i)
        assert result["isError"] == (prompt != "walk"), result
        if prompt == "hang":
            assert result["_meta"]["code"] == "TIMEOUT", result
    for i, (tool, args, action) in enumerate([
        ("load_motion", {"id": 2}, "load"), ("control_playback", {"action": "seek", "frame": 3}, "seek"),
        ("get_character", {}, "get_character"),
        ("export_motion", {}, "export_motion")
    ], 11):
        call(i, tool, **args)
        key, expires, op, *values = wait_file()
        assert op == action, op
        assert int(values[-1]) == args.get("frame", args.get("id", 0))
        inbox.unlink()
        (folder / f"gravity-{key}.reply").write_text('{"mock":true}\n')
        assert receive(i)["structuredContent"]["mock"]
    png = base64.b64decode("iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII=")
    for mode in ("path", "inline", "oversize", "wrong_path", "invalid"):
        args = {} if mode == "path" else {"inline_image": True}
        call(mode, "capture_viewport", **args)
        key, _, op, *_ = wait_file()
        assert op == "capture_viewport"
        inbox.unlink()
        path = folder / f"viewport-{key}.png"
        path.write_bytes(b"bad" if mode == "invalid" else png)
        if mode == "oversize":
            with path.open("ab") as file:
                file.truncate(4 * 1024 * 1024 + 1)
        reported = folder / "other.png" if mode == "wrong_path" else path
        tmp = folder / "reply.tmp"
        tmp.write_text(json.dumps({"png": str(reported)}))
        tmp.rename(folder / f"gravity-{key}.reply")
        result = receive(mode)
        if mode in ("wrong_path", "invalid"):
            assert result["isError"], result
            continue
        data = result["structuredContent"]
        assert data["imageIncluded"] == (mode == "inline")
        assert data["png"] == str(path)
        if mode == "inline":
            image = result["content"][1]
            assert image["type"] == "image" and image["mimeType"] == "image/png"
            assert base64.b64decode(image["data"], validate=True) == png
        else:
            assert len(result["content"]) == 1
    call("bad", "capture_viewport", inline_image="false")
    assert receive("bad")["isError"]
    call(16, "control_playback", action="seek", frame=5000)
    assert receive(16)["isError"]
    call(17, "list_motions")
    clips = receive(17)["structuredContent"]["motions"]
    assert [clip["id"] for clip in clips] == [42]
    call(18, "archive_motion", id=42)
    archive = Path(receive(18)["structuredContent"]["archive"])
    assert archive.parent.samefile(folder / "build/mcp-archive")
    assert (archive / "motion.csv").is_file()
    time.sleep(1.2)
    call(19, "status")
    assert not receive(19)["structuredContent"]["modelLoaded"]


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        main = folder / "apps/avatelier/main.cpp"
        main.parent.mkdir(parents=True)
        main.touch()
        clip = folder / "build/mcp-results/kimodo-42"
        clip.mkdir(parents=True)
        (clip / "motion.csv").touch()
        (clip / "motion.npz").touch()
        (folder / "eve.exe").touch()
        worker = folder / "worker"
        worker.write_text(WORKER)
        worker.chmod(0o700)
        env = dict(os.environ, AVATELIER_STUDIO=tmp, AVATELIER_KIMODO_EXE=str(worker),
                   AVATELIER_KIMODO_TIMEOUT="1", AVATELIER_KIMODO_IDLE="1")
        with subprocess.Popen([Path(sys.argv[1]).resolve(), "mcp"], cwd=folder, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              text=True, env=env) as process:
            try:
                run(process, folder, env)
            finally:
                process.stdin.close()
                process.wait(timeout=4)
        assert process.returncode == 0
        print("MCP concurrency PASS")
