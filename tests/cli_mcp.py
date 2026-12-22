"""Exercise the public executable, including the stdio MCP session."""
import json
import subprocess
import sys


def invoke(*args, data=""):
    return subprocess.run([sys.argv[1], *args], input=data, text=True,
                          capture_output=True, timeout=90)


def check(ok, detail):
    if not ok:
        raise RuntimeError(detail)


bad = invoke("unknown")
check(bad.returncode == 2 and "usage:" in bad.stderr, bad)
for args in [("body", "--legs", "abc", "1"), ("garment", "-")]:
    bad = invoke(*args, data="invalid pattern\n")
    check(bad.returncode in (1, 2) and not bad.stdout, bad)
good = invoke("garment", sys.argv[2])
good.check_returncode()
check(len(json.loads(good.stdout)["seams"]) == 4, good.stdout)

requests = [
    ("tools/list", {}),
    ("initialize", {"protocolVersion": "2025-03-26"}),
    ("notifications/initialized", {}),
    ("tools/list", {}),
    ("tools/call", {"name": "missing"}),
    ("ping", {}),
]
lines = []
for i, (method, params) in enumerate(requests):
    msg = dict(jsonrpc="2.0", method=method, params=params)
    if i != 2:
        msg["id"] = i
    lines.append(json.dumps(msg))
session = invoke("mcp", data="\n".join(lines) + "\n")
session.check_returncode()
answers = [json.loads(line) for line in session.stdout.splitlines()]
check([r["id"] for r in answers] == [0, 1, 3, 4, 5], answers)
check(all(r["jsonrpc"] == "2.0" for r in answers), answers)
check(answers[0]["error"]["code"] == -32002, answers)
init = answers[1]["result"]
check(init["protocolVersion"] == "2025-03-26" and "tools" in init["capabilities"], init)
names = {tool["name"] for tool in answers[2]["result"]["tools"]}
check({"avatelier_simulate_gravity", "avatelier_kimodo_generate"} <= names, names)
check(answers[3]["error"]["code"] == -32602 and answers[4]["result"] == {}, answers)
