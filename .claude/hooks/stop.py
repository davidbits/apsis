#!/usr/bin/env python3
"""SubagentStop: log token use, and hold a worker until its task branch verifies."""
import json
import subprocess
import sys
from pathlib import Path

USAGE_KEYS = ("input_tokens", "output_tokens", "cache_creation_input_tokens", "cache_read_input_tokens")


def git(directory, *args):
    return subprocess.run(["git", "-C", directory, *args], capture_output=True, text=True).stdout.strip()


def tokens(transcript):
    total = dict.fromkeys(USAGE_KEYS, 0)
    for line in Path(transcript).read_text().splitlines():
        usage = (json.loads(line).get("message") or {}).get("usage") or {}
        for key in USAGE_KEYS:
            total[key] += usage.get(key) or 0
    return total


def main():
    event = json.load(sys.stdin)
    top = git(event["cwd"], "rev-parse", "--show-toplevel")
    main_checkout = Path(git(top, "rev-parse", "--path-format=absolute", "--git-common-dir")).parent
    branch = git(top, "branch", "--show-current")

    entry = {"agent": event.get("agent_type"), "branch": branch, **tokens(event["agent_transcript_path"])}
    with open(main_checkout / ".claude/ledger.jsonl", "a") as ledger:
        ledger.write(json.dumps(entry) + "\n")

    if branch.startswith("task/") and not event.get("stop_hook_active"):
        result = subprocess.run(["cargo", "xtask", "verify"], cwd=top, capture_output=True, text=True)
        if result.returncode:
            print(f"Task branch does not verify. Fix it, then finish.\n{result.stderr[-4000:]}", file=sys.stderr)
            sys.exit(2)


main()
