//! The `apsis-viewer` binary: the native viewer's window.
use std::process::ExitCode;

fn main() -> ExitCode {
    match apsis_viewer::gui::run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("apsis-viewer: {error}");
            ExitCode::FAILURE
        }
    }
}
