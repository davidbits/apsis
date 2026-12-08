---
name: docs
description: Rules for comments and rustdoc - what must be written down, what must not. Apply when writing or reviewing any Rust code.
---
# Comments and documentation

A comment says what the code cannot. If deleting it loses nothing, delete it.

## Comments

Write a comment only for:
- **Why**: a non-obvious reason, constraint or trade-off.
- **Physics the types do not carry**: units, reference frame, epoch and time scale.
- **Source**: one line citing the algorithm, e.g. `// Vallado 5e, Algorithm 9`.
- **Tolerance origin**: where a numerical threshold comes from.

Never: restate the code, narrate steps, leave commented-out code, or write `TODO` / `FIXME` (the gate rejects them;
unfinished work goes in your report).

## Rustdoc

- Every public item has a doc comment (the gate enforces it). One line, stating what the signature does not:
  units, frame, valid range, invariant. `/// Gravitational parameter, m^3/s^2.` not `/// The mu field.`
- A longer doc is allowed only when a caller would misuse the item without it.
- A function that can panic has a `# Panics` section. Prefer not panicking. No `# Errors` sections: the error type says it.
- Each crate root (`lib.rs`) has a `//!` summary and one runnable example of its main entry point, using `?`,
  never `unwrap`. No per-item examples unless the usage is not obvious from the types.
- Link other items with intra-doc links, ``[`Type`]``; the gate fails on broken ones.
- A physical model's explanation lives in the `//!` doc of its module, next to the code, with its reference.
  No README per crate and no prose file that repeats the code.
- Private items get a doc comment only under the comment rules above.

Decisions go in `docs/adr/`, progress in `docs/plan.md`. Nothing else is written outside rustdoc unless a contract asks.
