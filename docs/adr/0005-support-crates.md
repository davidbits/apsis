# 0005. Error and test support crates

Status: accepted
Date: 2026-12-08

## Decision
Library crates define typed error enums with `thiserror`. Tests compare floating-point values with `approx` and
state invariants with `proptest`. `anyhow` stays in binaries and `xtask`, never in a library signature.

| Crate | Exact version | Licence | Use |
|---|---|---|---|
| `thiserror` | 2.0.21 | MIT OR Apache-2.0 | `#[derive(Error)]` on library error enums |
| `approx` | 0.5.1 | Apache-2.0 | dev-dependency: relative and absolute comparisons |
| `proptest` | 1.12.0 | MIT OR Apache-2.0 | dev-dependency: property tests |

## Why
The workspace lints allow `missing_errors_doc` because "a typed error documents itself", so every fallible
library function needs an error enum; `thiserror` writes the `Display` and `Error` impls that would otherwise
be hand-rolled per enum. The `testing` and `numerics-validation` skills already require `approx` and `proptest`.
`approx` is pinned to 0.5.1, not the newer 0.7.0, because `nalgebra` 0.35.0 implements the `approx` 0.5 traits
for its vectors (`cargo tree -p apsis-core`): a second `approx` version could not compare a `Vector3`.
No prototype: all three are derive or test-only crates with no numerical behaviour of their own.

## Rejected
- Hand-written `Display` and `Error` impls: about ten lines per enum that `thiserror` generates.
- `snafu` (already in the tree through `hifitime`): context selectors add API surface the error enums do not need.
- `anyhow` in libraries: callers could not match on the failure.
- `approx` 0.7.0: `nalgebra` 0.35.0 does not implement its traits.
- `float-cmp`, `assert_float_eq`: no `nalgebra` integration.
