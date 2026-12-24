//! The `apsis-viewer` binary: it has no interface until ADR 0058 is decided.
use std::process::ExitCode;

fn main() -> ExitCode {
    eprintln!("apsis-viewer: no interface yet (ADR 0058)");
    ExitCode::from(2)
}
