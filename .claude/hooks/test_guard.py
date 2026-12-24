#!/usr/bin/env python3
"""Cases for the Bash rules in guard.py. Run after editing it: `python3 .claude/hooks/test_guard.py`."""
import json
import subprocess
import sys
from pathlib import Path

GUARD = Path(__file__).with_name("guard.py")
SCRATCH = "/home/davidyoung/claude-scratch/prototype"
PROJECT = GUARD.parents[2]

BLOCKED = [
    "git add -A",
    "git push",
    f"cd {SCRATCH} && git push",
    'git commit --no-verify -m "x"',
    'git commit -n -m "x"',
    'git commit -m "x" -n',
    'git commit -qn -m "x"',
    'git commit -m "x" --no-verif',
    "cd a && git commit -m x -n",
    "cargo test",
    "env X=1 cargo test",
    "PROPTEST_RNG_SEED=3 cargo nextest run",
    "cd a && A=1 B= cargo build",
    "cd crates && cargo clippy",
    f"cd {PROJECT} && cargo build",
    f"cd {PROJECT}/.claude/worktrees/x && cargo test -p a",
]
ALLOWED = [
    "git add tasks/T-0001.toml",
    "git commit -q -m \"open $(sed -n 's/a/b/p' f)\"",
    'git commit -m "fix: handle -n flag"',
    'git commit --amend -m "x"',
    'git commit -m "x"; sed -n 1p f',
    'git commit -m "line one\n\nbody -n here"',
    'git commit -am "x" && grep -n foo bar',
    "cargo xtask check",
    "PROPTEST_RNG_SEED=3 cargo xtask quick -p a",
    "sh xtask/start.sh T-0001",
    'echo "x=1 cargo test"',
    f"cd {SCRATCH} && cargo build --release",
    f"cd {SCRATCH} && systemd-run --user --scope -- cargo test",
]


def blocked(command):
    event = {"tool_name": "Bash", "cwd": ".", "tool_input": {"command": command}}
    run = subprocess.run([sys.executable, "-I", GUARD], input=json.dumps(event), capture_output=True, text=True)
    return run.returncode == 2


wrong = [c for c in BLOCKED if not blocked(c)] + [c for c in ALLOWED if blocked(c)]
for command in wrong:
    print(f"FAIL {command!r}")
sys.exit(bool(wrong))
