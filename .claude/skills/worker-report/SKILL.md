---
name: worker-report
description: The protocol every worker follows for a task contract, from first step to final report.
---
# Worker protocol

1. `git switch -c task/<id>`, then read `tasks/<id>.toml`. Read only the files `goal` names and what they lead to.
   If the contract has `tests = "<other id>"`, restart the branch on those tests before any edit:
   `git reset --hard task/<other id>`. They are the definition of correct; you cannot edit them. If one looks
   wrong, report `BLOCKED` with the test name and your evidence.
2. Edit only paths the contract `owns`. A hook blocks the rest; if you need one, that is a `BLOCKED` report.
3. Verify with `cargo xtask check -p <crate>` while working. It prints one line per step and a log path on failure;
   read the log with `rg` or a line range, never whole.
4. Commit per the `atomic-commit` skill. Apply the `simplify` skill to your diff before each commit.
5. Finish with `cargo xtask verify`. You cannot stop until it passes or you are blocked.
   For tests whose model is a later task, verify runs only fmt, typos and markers: the tests cannot compile yet,
   so check every name and signature against the contract by reading.

Your final message is exactly this, and nothing else:

```
DONE | BLOCKED
worktree: <absolute path>
commits: <count>
accept: <each criterion> - met | not met (why)
notes: <at most three lines: decisions the lead must know, or what blocks you>
```
