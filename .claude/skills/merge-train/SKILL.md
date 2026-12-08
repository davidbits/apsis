---
name: merge-train
description: How the lead lands a finished task branch on main and cleans up. Use after review approves a task.
---
# Merge train

From the main checkout, one task at a time:

```
cargo xtask merge <id>
```

It rebases `task/<id>` onto `main`, re-runs scope, size, commit and gate checks, fast-forwards `main`,
removes the worktree and branch, and commits the removal of `tasks/<id>.toml`. History stays linear and every
worker commit survives; never squash.

For a model task with `tests = "<id>"`, merge the model task only: the train rebases the test branch, then the
model branch on top of it, runs the full gate on the stack, closes both contracts and removes the stub.

- `FAIL rebase`: send the branch back to its worker with the conflicting files; it rebases and reports again.
- Any other `FAIL`: send the printed failure to the worker verbatim. Do not fix code yourself.
- After a merge, every other open task branch is behind `main`. That is fine; each is rebased at its own merge.
