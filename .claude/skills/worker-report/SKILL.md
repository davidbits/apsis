---
name: worker-report
description: The protocol every worker follows for a task contract, from first step to final report.
---
# Worker protocol

1. `sh xtask/start.sh <id>` (the task branch, and a warm `target`), then read `tasks/<id>.toml`. Read the files
   `goal` names and what they lead to.
   If the contract has `tests = "<other id>"`, restart the branch on those tests before any edit:
   `git reset --hard task/<other id>`. They are the definition of correct; you cannot edit them. If one looks
   wrong, report `BLOCKED` with the test name and your evidence. `tasks/<id>.stub/` holds your exact public
   signatures; replace its `unimplemented!()` bodies in the real file.
2. Edit only paths the contract `owns`. A hook blocks the rest, and a commit that stages any other file is
   rejected, whichever tool edited it; if you need one, that is a `BLOCKED` report.
3. While working: `cargo xtask quick -p <crate>` formats the tree, then runs typos, clippy and the crate's
   tests. It prints one line per step with its seconds and a log path on failure; read the log with `rg` or a
   line range, never whole. Run it after every change worth checking: it is the cheap one.
4. Commit per the `atomic-commit` skill. Apply the `simplify` skill to your diff before each commit.
5. Finish with `cargo xtask verify`, once: scope, commit messages, a clean tree, then the gate your tier asks
   for. You cannot stop until it passes or you are blocked. The merge runs every step and every test again.
   - `tier = "surface"`: verify is the quick gate. No mutation testing, no `check`.
   - Core (no `tier`): verify runs every step on your crates and the crates that depend on them, without the
     four slowest tests. Before it, run `cargo xtask mutants` once if the task adds logic (`testing` skill).
   When the lead sends findings back: fix them, `quick` as you go, `verify` once at the end; core tasks run
   `cargo xtask mutants <the commit your last run tested>` only if the fix adds logic. Never run two cargo
   commands at a time in one worktree, and never the whole workspace's tests yourself.
   For tests whose model is a later task, verify compiles and lints them against the model's stub in
   `tasks/<model id>.stub/`, so a wrong name or a clippy error fails here. They cannot run yet: no value or
   tolerance is checked until the model exists.
6. Keep logs, probes and pictures in `/home/davidyoung/claude-scratch/apsis-<id>/`, never in the repo or `/tmp`.

Your final message is exactly this, and nothing else:

```
DONE | BLOCKED
worktree: <absolute path>
commits: <count>, <Rust lines added, from verify's `size` line>
accept: <each criterion> - met | not met (why)
pictures: <absolute paths, surface tasks only>
notes: <at most five lines: decisions you made that the lead must know, what you left out, or what blocks you>
```
