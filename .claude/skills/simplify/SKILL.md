---
name: simplify
description: The code style bar - fewest statements at equal clarity, no bloat. Apply before every commit and when reviewing.
---
# Simplify

When two versions behave the same, the one with fewer statements wins. Five statements beat ten, every time.
The limit is clarity: do not pack logic into a line a reader must untangle, and never hide a unit, frame or
epoch conversion inside a chain.

Delete on sight:
- Comments that restate the code, and doc comments that restate the name. Comment only why.
- A wrapper that only forwards to a library call. Call the library.
- A trait with one implementation, a generic with one instantiation, a builder for three fields.
- Options, parameters and config nobody uses yet. Code for today's contract only.
- Checks for states the types already rule out. Make invalid states unrepresentable instead.
- Intermediate variables used once that add no name worth having.
- `clone`, `collect` and allocation that an iterator or borrow avoids.
- Hand-written loops that are an iterator adaptor; `match` arms that are `?`, `map` or `unwrap_or`.
- Dead code, commented-out code, `TODO`s, re-exports nobody imports.
- Anything a maintained crate in `[workspace.dependencies]` already does.

Numerical code: reordering floating-point operations changes results. A simplification is valid only if
`cargo xtask check` still passes with tolerances untouched.

Finish by asking of each remaining line: would the code be wrong without it? If not, remove it.
