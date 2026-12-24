#!/usr/bin/env python3
"""PreToolUse guard. Exit 2 blocks the call; stderr tells the agent what to do instead."""
import json
import re
import subprocess
import sys
import tomllib
from fnmatch import fnmatch
from pathlib import Path

# Matches at a command word: the start of a line, or after a shell separator or a `--` wrapper, past any
# `env` and `NAME=value` in front of it.
COMMAND = r"(?:^|[;&|(]|--)\s*(?:env\s+)?(?:\w+=\S*\s+)*"

BASH_RULES = [
    (r"git\s+add\s+(-A|--all|\.)(\s|$)", "Stage files by exact path: git add <path>..."),
    (
        # Quoted arguments are skipped whole, so a message or `$(sed -n ...)` inside one is not read as a flag.
        r"git\s+commit\b(?:[^;&|\n\"']|\"[^\"]*\"|'[^']*')*?\s(--no-v\w*|-[a-zA-Z]*n[a-zA-Z]*)(\s|$)",
        "Git hooks are part of the gate. Fix what they report.",
    ),
    (r"git\s+push\b", "This repo is local-only. The lead merges with `cargo xtask merge <id>`."),
]
# Applies inside the project only: a prototype outside it has no gate.
CARGO_RULE = (
    r"cargo\s+(build|check|clippy|test|nextest)\b",
    "Use `cargo xtask quick [-p <crate>]` while working (or `check -p <crate>` for every step): one line per "
    "step, full logs in target/xtask/.",
)
PROJECT = Path(__file__).resolve().parents[2]


def deny(reason):
    print(f"BLOCKED: {reason}", file=sys.stderr)
    sys.exit(2)


def git(directory, *args):
    return subprocess.run(["git", "-C", directory, *args], capture_output=True, text=True).stdout.strip()


def check_read(path):
    if path.name == "Cargo.lock" or "target" in path.parts:
        deny(f"{path.name} is generated. Use `cargo tree`, or search the log the gate printed with rg.")


def check_write(path):
    parent = next(p for p in path.parents if p.is_dir())
    top = git(parent, "rev-parse", "--show-toplevel")
    if not top or not path.is_relative_to(top):
        return
    rel = path.relative_to(top).as_posix()
    if "/.claude/worktrees/" not in f"{top}/":
        if rel.startswith(("crates/", "apps/")):
            deny("Code is never edited in the main checkout. Write a task contract and dispatch a worker.")
        return
    branch = git(top, "branch", "--show-current")
    if not branch.startswith("task/"):
        deny("This worktree is not on a task branch. Run `sh xtask/start.sh <id>` first.")
    contract = Path(top, "tasks", branch.removeprefix("task/") + ".toml")
    if not contract.is_file():
        deny(f"No contract at {contract}. The branch name must match a file in tasks/.")
    owns = tomllib.loads(contract.read_text())["owns"]
    if not any(fnmatch(rel, pattern) for pattern in owns):
        deny(f"{rel} is outside this task's owned paths {owns}. Stay in scope and report the need to the lead.")


def main():
    event = json.load(sys.stdin)
    tool, tool_input = event["tool_name"], event["tool_input"]
    if tool == "Bash":
        command = tool_input["command"]
        target = re.match(r"\s*cd\s+(/\S+)", command)
        outside = target and not Path(target[1]).resolve().is_relative_to(PROJECT)
        for pattern, reason in BASH_RULES + [CARGO_RULE] * (not outside):
            if re.search(COMMAND + pattern, command, re.MULTILINE):
                deny(reason)
        return
    path = Path(event["cwd"], tool_input["file_path"])
    if tool == "Read":
        check_read(path)
    else:
        check_write(path)


main()
