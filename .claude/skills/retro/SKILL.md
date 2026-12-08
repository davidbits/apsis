---
name: retro
description: Turn an agent mistake into a deterministic check so it cannot recur. Use when a review, merge or gate catches something a tool could have caught earlier.
---
# Retro

Prose rules are advice; checks are rules. For each mistake, add the cheapest check that would have caught it:

1. A clippy lint in `[workspace.lints]` or `clippy.toml`.
2. A rule in `.claude/hooks/guard.py`, with a message saying what to do instead.
3. A step or assertion in `xtask`.
4. Only if none fits: one line in the relevant skill.

Every failure message names the fix, because the agent reading it has no other context.
Commit the check on `main` as `chore(tooling): ...` before dispatching more work. Remove checks that never fire.
