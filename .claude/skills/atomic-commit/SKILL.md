---
name: atomic-commit
description: Commit rules for every agent that writes - one logical change per commit, Conventional Commits, exact-path staging.
---
# Atomic commits

- One commit is one logical change that passes the gate on its own. Tests go in the commit of the code they test.
- Commit as soon as a change is complete; do not batch a session into one commit.
- Stage by exact path: `git add <path>...`. `git add -A` and `git add .` are blocked.
- Message: `<type>(<crate>): <imperative summary>`, lower case, no trailing period, at most 72 characters.
  Types: `feat`, `fix`, `refactor`, `perf`, `test`, `docs`, `chore`. Add a body only to say why.
- A core commit may add at most 300 Rust lines. Larger means it is not atomic: split it. A surface task has
  no such limit: a new panel is one commit.
- Never use `--no-verify` or amend a commit that is already on `main`. No attribution lines.
