---
name: library-first
description: Procedure before adding a dependency or writing something a library might provide, and the ADR template that records the decision.
---
# Library first

Hand-rolling is allowed only when no maintained crate is correct enough, fast enough, or has the feature.

Before writing a non-trivial algorithm, parser or data structure:
1. Check `[workspace.dependencies]` and `docs/adr/` - the choice may be made already.
2. Otherwise search crates.io and lib.rs. For each candidate check: last release, licence, open correctness issues.
3. Licence must pass `deny.toml`: MIT, Apache-2.0, BSD, ISC, Zlib, MPL-2.0. GPL, LGPL and AGPL are out.
4. Prove the candidate with a prototype against a reference value before committing to it.

Workers never choose a dependency themselves: report `BLOCKED` with the candidate. Once an ADR exists, the
lead writes the exact `[workspace.dependencies]` line, with an exact version, into the contract of the first
task that uses it.

## ADR template

`docs/adr/NNNN-short-title.md`, at most one page (60 lines). A table or code block the contract asks for
may follow the Decision paragraph:

```markdown
# NNNN. Title

Status: accepted | superseded by NNNN
Date: YYYY-MM-DD

## Decision
One paragraph: what we do.

## Why
The requirement that drove it, and the evidence (prototype result, benchmark, reference comparison).

## Rejected
Each alternative and the one reason it lost.
```
