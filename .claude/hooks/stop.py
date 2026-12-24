#!/usr/bin/env python3
"""SubagentStop: log token use, and hold a worker until its task branch verifies."""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

USAGE_KEYS = ("input_tokens", "output_tokens", "cache_creation_input_tokens", "cache_read_input_tokens")


def git(directory, *args):
    return subprocess.run(["git", "-C", directory, *args], capture_output=True, text=True).stdout.strip()


def busy(top):
    """A cargo run of the worker's own is live in this worktree: a second one would share its `target/tmp`."""
    for process in Path("/proc").glob("[0-9]*"):
        try:
            inside = Path(os.readlink(process / "cwd")).is_relative_to(top)
            if inside and b"cargo" in (process / "cmdline").read_bytes():
                return True
        except OSError:
            continue
    return False


def tokens(transcript):
    total = dict.fromkeys(USAGE_KEYS, 0)
    for line in transcript.splitlines():
        usage = (json.loads(line).get("message") or {}).get("usage") or {}
        for key in USAGE_KEYS:
            total[key] += usage.get(key) or 0
    return total


def main():
    event = json.load(sys.stdin)
    top = git(event["cwd"], "rev-parse", "--show-toplevel")
    main_checkout = Path(git(top, "rev-parse", "--path-format=absolute", "--git-common-dir")).parent
    branch = git(top, "branch", "--show-current")

    transcript = Path(event["agent_transcript_path"]).read_text()
    task = re.search(r"\bT-\d{4}\b", transcript)  # every dispatch prompt starts `Task <id>.`
    entry = {"agent": event.get("agent_type"), "task": task and task[0], **tokens(transcript)}
    with open(main_checkout / ".claude/ledger.jsonl", "a") as ledger:
        ledger.write(json.dumps(entry) + "\n")

    if branch.startswith("task/") and not event.get("stop_hook_active") and not busy(top):
        # In the capped background slice: `xtask`'s own build, and a compiler cache server it may start, would
        # otherwise run at the desktop's weight (docs/research/dev-cpu.md).
        quiet = ["systemd-run", "--user", "--scope", "--quiet", "--slice=background-apsis.slice", "--"]
        result = subprocess.run([*quiet, "cargo", "xtask", "verify"], cwd=top, capture_output=True, text=True)
        if result.returncode:
            print(f"Task branch does not verify. Fix it, then finish.\n{result.stderr[-4000:]}", file=sys.stderr)
            sys.exit(2)


main()
