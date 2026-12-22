"""Check independent body options and the Studio file protocol without a GPU."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from mcp_stdio import call, send


def check_body(exe):
    def mesh(*options):
        return subprocess.check_output([exe, "body", "--detailed", "--quads", *options],
                                       timeout=90)

    for supplied, defaults in [
        (["--hand", "0.93", "0.97", "0.95"], ["--foot", "1", "1", "1"]),
        (["--gaze", "15", "5"], ["--eyelids", "1", "1"]),
        (["--nose-width", "0.35", "-0.2"], ["--face", "1", "1", "1", "1"]),
    ]:
        actual = mesh(*supplied)
        assert actual and actual == mesh(*supplied, *defaults), supplied


def check_studio(exe, folder):
    env = dict(os.environ, AVATELIER_STUDIO=str(folder))
    with subprocess.Popen([exe, "mcp"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, encoding="utf-8", env=env) as client:
        send(client, {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {
            "protocolVersion": "2025-06-18", "capabilities": {},
            "clientInfo": {"name": "test", "version": "1"}}})
        send(client, {"jsonrpc": "2.0", "method": "notifications/initialized"})

        def status():
            return call(client, "avatelier_simulate_gravity", {"action": "status"}, 2)

        assert status()["isError"]
        with ThreadPoolExecutor(max_workers=1) as pool:
            for host in ("studio", "eve"):
                marker = folder / (host + ".exe" if os.name == "nt" else host)
                marker.touch()
                result = pool.submit(status)
                request = folder / "gravity.request"
                deadline = time.monotonic() + 5
                while not request.exists() and not result.done() and time.monotonic() < deadline:
                    time.sleep(0.01)
                assert request.exists(), host
                key, _, action, *_ = request.read_text().split()
                assert action == "status"
                reply = folder / "pending"
                reply.write_text("1 1 1 42 0 -9810 0 0.25\n", encoding="ascii")
                reply.rename(folder / f"gravity-{key}.reply")
                assert result.result(timeout=5)["structuredContent"]["frames"] == 42
                assert not request.exists()
                marker.unlink()


if __name__ == "__main__":
    executable = str(Path(sys.argv[1]).resolve())
    with tempfile.TemporaryDirectory() as directory:
        check_studio(executable, Path(directory))
    check_body(executable)
    print("CLI and Studio protocol regression checks passed")
