"""Check exact main push jobs before publication or install branch rules."""
import json
import os
import subprocess
import sys

JOBS = {
    "ci.yml": {"Core / ubuntu-24.04", "Core / windows-2025", "Core / macos-15",
               "Trimmed EVEngine / Windows", "Linux Debug + ASan + UBSan"},
    "publish-docs.yml": {"build"},
}


def api(path, method="GET", payload=None):
    repo = os.environ.get("GH_REPO", "EVEngine/Avatelier")
    args = ["gh", "api", "-X", method, f"repos/{repo}/{path}"]
    if payload is not None:
        args += ["--input", "-"]
    return json.loads(subprocess.check_output(
        args, text=True, input=json.dumps(payload) if payload else None))


def verify(sha):
    for workflow, required in JOBS.items():
        runs = api(f"actions/workflows/{workflow}/runs?branch=main&event=push&head_sha={sha}&per_page=1")
        run = next(iter(runs["workflow_runs"]), None)
        if not run or run["head_sha"] != sha or run["conclusion"] != "success":
            raise SystemExit(f"No successful latest main push for {workflow} at {sha}")
        jobs = api(f"actions/runs/{run['id']}/jobs?filter=latest&per_page=100")["jobs"]
        missing = required - {j["name"] for j in jobs if j["conclusion"] == "success"}
        if missing:
            raise SystemExit(f"Missing successful jobs: {sorted(missing)}")


def protect():
    name = "Avatelier required CI"
    checks = [{"context": job, "integration_id": 15368}
              for job in sorted(set.union(*JOBS.values()))]
    rules = [
        {"type": "deletion"}, {"type": "non_fast_forward"},
        {"type": "pull_request", "parameters": {
            "required_approving_review_count": 0, "dismiss_stale_reviews_on_push": False,
            "require_code_owner_review": False, "require_last_push_approval": False,
            "required_review_thread_resolution": True}},
        {"type": "required_status_checks", "parameters": {
            "strict_required_status_checks_policy": True, "required_status_checks": checks}},
    ]
    body = dict(name=name, target="branch", enforcement="active", rules=rules,
                conditions={"ref_name": {"include": ["refs/heads/dev", "refs/heads/main"],
                                         "exclude": []}})
    existing = [r for r in api("rulesets?includes_parents=false&per_page=100") if r["name"] == name]
    if existing:
        api(f"rulesets/{existing[0]['id']}", "PUT", body)
    else:
        api("rulesets", "POST", body)
    for branch in ("main", "dev"):
        active = api(f"rules/branches/{branch}")
        if not all(any(a["type"] == rule["type"] and all(
                a.get("parameters", {}).get(k) == v for k, v in rule.get("parameters", {}).items())
                for a in active) for rule in rules):
            raise SystemExit(f"Check effective rules on {branch}")
        print(f"Verified protection for {branch}")


if __name__ == "__main__":
    if sys.argv[1:] == ["--protect"]:
        protect()
    else:
        verify(sys.argv[1])
