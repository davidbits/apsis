//! Stub of the `apsis` command line (ADR 0012): the signature T-0039 implements and T-0038 tests.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use std::ffi::OsString;
use std::io::Write;

/// Runs the command line `args` (the program name first), writing the deterministic summary to `stdout`.
///
/// A usage error is returned as a `clap::Error` inside the `anyhow::Error`.
pub fn execute(
    args: impl IntoIterator<Item = OsString>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    unimplemented!()
}
