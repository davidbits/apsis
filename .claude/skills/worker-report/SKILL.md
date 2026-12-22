---
name: worker-report
description: The protocol every worker follows for a task contract, from first step to final report.
---
# Worker protocol

1. `git switch -c task/<id>`, then read `tasks/<id>.toml`. Read only the files `goal` names and what they lead to.
   If the contract has `tests = "<other id>"`, restart the branch on those tests before any edit:
   `git reset --hard task/<other id>`. They are the definition of correct; you cannot edit them. If one looks
   wrong, report `BLOCKED` with the test name and your evidence. `tasks/<id>.stub/` holds your exact public
   signatures; replace its `unimplemented!()` bodies in the real file.
2. Edit only paths the contract `owns`. A hook blocks the rest, and a commit that stages any other file is
   rejected, whichever tool edited it; if you need one, that is a `BLOCKED` report.
3. Verify with `cargo xtask check -p <crate>` while working. It prints one line per step and a log path on failure;
   read the log with `rg` or a line range, never whole.
4. Commit per the `atomic-commit` skill. Apply the `simplify` skill to your diff before each commit.
5. Finish with `cargo xtask verify`, once. It runs the gate on the crates your branch changed and the crates
   that depend on them, not the workspace. You cannot stop until it passes or you are blocked.
   When the lead sends review findings back: fix them, check with `cargo xtask check -p <crate>` as you go, run
   `cargo xtask mutants <the commit your last run tested>` only if the fix adds logic, and run `verify` once at
   the end. Never run two of these at a time in one worktree, and never the whole workspace's tests yourself.
   For tests whose model is a later task, verify compiles and lints them against the model's stub in
   `tasks/<model id>.stub/`, so a wrong name or a clippy error fails here. They cannot run yet: no value or
   tolerance is checked until the model exists.

Your final message is exactly this, and nothing else:

```
DONE | BLOCKED
worktree: <absolute path>
commits: <count>
accept: <each criterion> - met | not met (why)
notes: <at most three lines: decisions the lead must know, or what blocks you>
```
