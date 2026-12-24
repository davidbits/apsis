---
name: testing
description: How tests are organised and what makes a test worth having. Apply when writing or reviewing any test.
---
# Testing

A test exists to fail when behaviour is wrong. Before keeping one, name the bug it would catch.

## Layout

- Unit tests: `#[cfg(test)] mod tests` at the bottom of the file they test; may use private items.
- Reference, property and end-to-end tests: `crates/<crate>/tests/*.rs`, through the public API only.
- Shared helpers: `tests/common/mod.rs`. Data: `tests/fixtures/` (see `numerics-validation`).
- Property tests run with a fixed seed (`PROPTEST_RNG_SEED` in `.cargo/config.toml`). A failure found with another
  seed becomes an explicit, named test case with its input written out; do not rely on a regressions file.
- Binaries keep logic in a library so it can be tested.

## Never

- **Tautologies**: asserting a value equals itself, only that it is non-null or finite, or only that nothing panicked.
- **Copied expectations**: an expected value taken from the code's own output. Expected values come from the
  reference in the contract, with the source cited beside them.
- **Re-implementation**: computing the expected value with the same formula as the code under test.
- **Snapshot tests (`insta`) of physical values**: a snapshot is a copied expectation. Snapshots are for CLI
  output and file formats only.
- Tests of a dependency's behaviour, of trivial accessors, or two tests that fail for the same reason.
- Weakening a test or tolerance to make it pass. If the test is wrong, report it; do not edit it.

## Always

- One behaviour per test, named for it: `apoapsis_radius_matches_vallado_2_1`.
- Table-driven cases over copy-pasted tests. The `simplify` skill applies to tests too.
- Floating-point comparison through `approx` with an explicit relative tolerance.
- Deterministic: fixed seeds, no wall clock, no network, no dependence on test order.
- Test what the reviewer otherwise sends back: the entry production uses, not only a helper beneath it; every
  error arm; each step of an operation with more than one; a cut, short or missing input; and every value shown
  to a user is true or says it was not read.
- Core tier only (a surface task never runs it): run `cargo xtask mutants` before reporting `DONE` on any task
  that adds logic. A missed mutant is a bug no
  test would catch: add the missing assertion, or say in your report why the mutant is equivalent.
  Run it on the whole branch once, and report the commit it tested. After a later change, run
  `cargo xtask mutants <that commit>`: it mutates only what changed since.
