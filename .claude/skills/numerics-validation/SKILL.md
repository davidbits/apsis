---
name: numerics-validation
description: How physical models are proven correct - reference sources, tolerances, fixtures, determinism. Use when writing or judging tests for any numerical code.
---
# Numerics validation

Every physical model ships with a test against an authoritative reference. No reference, no merge.

- **Reference**: an analytical solution, a published worked example (Vallado, Montenbruck & Gill), SPICE, IERS
  data, or output of GMAT / Orekit / Basilisk. Never the implementation's own earlier output.
- **Tolerance**: stated in the test with its origin - the reference's precision, or the method's error order.
  Use `approx` relative comparisons. A tolerance loosened to make a test pass is a failed task.
- **Fixtures**: under the crate's `tests/fixtures/`, each with a header giving source, version, retrieval date
  and SHA-256. Fixtures are data, never edited by hand after creation.
- **Invariants**: property tests (`proptest`) for conservation of energy and momentum, round trips between
  representations, and frame transformations composing to identity.
- **Convergence**: integrators show the expected error order as the step halves.
- **Determinism**: the same input and seed give bit-identical output on one platform, including after
  snapshot and restore. Use a named seeded generator, never `StdRng` or thread RNG; no unordered iteration.
- **Units**: SI and `f64` internally. Every state carries its frame and epoch; time scales are explicit
  (`hifitime`), UTC only at boundaries.

A test must be able to fail: before trusting it, confirm it fails when the model is perturbed.
