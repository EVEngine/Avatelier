"""Speak stdio JSON-RPC to `avatelier mcp` without the Python MCP package."""
import base64
import json
from pathlib import Path
import subprocess
import sys
import time


def session(exe):
    return subprocess.Popen([exe, "mcp"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True, encoding="utf-8")


def send(process, message):
    process.stdin.write(json.dumps(message) + "\n")
    process.stdin.flush()
    if "id" not in message:
        return None
    line = process.stdout.readline()
    if not line:
        raise RuntimeError(process.stderr.read() or "avatelier mcp closed stdout")
    return json.loads(line)


def call(process, name, arguments, request_id):
    reply = send(process, {"jsonrpc": "2.0", "id": request_id, "method": "tools/call",
                           "params": {"name": name, "arguments": arguments}})
    if "result" not in reply:
        raise AssertionError(reply)
    return reply["result"]


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: mcp_stdio.py avatelier.exe [--studio] [--kimodo]")
    exe = sys.argv[1]
    early = session(exe)
    denied = send(early, {"jsonrpc": "2.0", "id": 1, "method": "tools/list"})
    assert denied["error"]["code"] == -32002
    early.stdin.close()
    early.wait(timeout=5)

    process = session(exe)
    try:
        initialized = send(process, {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {
            "protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "test", "version": "1"}}})
        assert initialized["result"]["serverInfo"]["name"] == "Avatelier"
        assert initialized["result"]["protocolVersion"] == "2025-06-18"
        send(process, {"jsonrpc": "2.0", "method": "notifications/initialized"})
        listed = send(process, {"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
        tools = {tool["name"]: tool for tool in listed["result"]["tools"]}
        assert set(tools) == {"avatelier_" + name for name in (
            "simulate_gravity", "kimodo_generate", "kimodo_warmup", "status", "get_character",
            "archive_motion", "load_motion", "control_playback", "capture_viewport", "list_motions", "export_motion")}
        for spec in tools.values():
            schema = spec["outputSchema"]
            assert schema["type"] == "object" and set(schema["required"]) <= set(schema["properties"])
        assert tools["avatelier_kimodo_generate"]["inputSchema"]["required"] == ["prompt"]
        assert call(process, "avatelier_kimodo_generate", {"prompt": "walk", "steps": 0}, 3)["isError"]
        for arguments in ({"action": "unknown"}, {"action": "enable", "gravity": [0, 0, 99999]},
                          {"action": "disable", "select_female": True}):
            assert call(process, "avatelier_simulate_gravity", arguments, 4)["isError"]
        if "--kimodo" in sys.argv:
            payload = {"prompt": "A person walks forward.", "frames": 30, "steps": 4, "seed": 42}
            first = None
            for reused in (False, True):
                result = call(process, "avatelier_kimodo_generate", payload, 10 + int(reused))
                assert not result["isError"], result
                data = result["structuredContent"]
                assert data["sessionReused"] is reused
                assert data["frames"] == 30
                if reused:
                    assert first != data["npz"]
                first = data["npz"]
                print(data)
        if "--studio" in sys.argv:
            request = 20

            def live(action, **kwargs):
                nonlocal request
                request += 1
                result = call(process, "avatelier_simulate_gravity", dict(action=action, **kwargs), request)
                assert not result["isError"], result
                print(action, result["structuredContent"], flush=True)
                return result["structuredContent"]

            initial = live("enable", select_female=True)
            assert initial["active"] and len(initial["blocks"]) == 4
            time.sleep(1.5)
            settled = live("status")
            assert settled["mesh_peak_mm"] > 0
            assert settled["frames"] > initial["frames"]
            assert all(block["dy_mm"] < 0 and block["tets"] == 288 for block in settled["blocks"])
            unloaded = live("enable", gravity=[0, 0, 0])
            assert unloaded["gravity"] == [0, 0, 0]
            time.sleep(2)
            released = live("status")
            assert abs(released["blocks"][0]["dy_mm"]) < abs(settled["blocks"][0]["dy_mm"])
            off = live("disable")
            assert not off["active"] and off["mesh_peak_mm"] == 0
            assert live("enable")["active"]
            character = call(process, "avatelier_get_character", {}, 40)["structuredContent"]
            assert len(character["skinMatricesColumnMajor"]) == 47
            if "--kimodo" in sys.argv:
                clip = int(Path(first).parent.name.split("-")[1])
                loaded = call(process, "avatelier_load_motion", {"id": clip}, 41)["structuredContent"]
                assert loaded["frames"] == 30
                state = call(process, "avatelier_control_playback", {"action": "seek", "frame": 10}, 42)
                assert state["structuredContent"]["frame"] == 10
                exported = call(process, "avatelier_export_motion", {}, 43)["structuredContent"]
                assert Path(exported["csv"]).is_file()
            capture = call(process, "avatelier_capture_viewport", {"inline_image": True}, 44)
            screenshot = capture["structuredContent"]
            raw = Path(screenshot["png"]).read_bytes()
            assert raw.startswith(b"\x89PNG")
            assert screenshot["imageIncluded"] == (len(raw) <= 4 * 1024 * 1024)
            if screenshot["imageIncluded"]:
                assert base64.b64decode(capture["content"][1]["data"], validate=True) == raw
        print("MCP PASS")
    finally:
        process.stdin.close()
        process.wait(timeout=5)


if __name__ == "__main__":
    main()
