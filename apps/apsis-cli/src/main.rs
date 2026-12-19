//! The `apsis` binary: a thin shell over [`apsis_cli::execute`].
use std::process::ExitCode;

fn main() -> ExitCode {
    let Err(e) = apsis_cli::execute(std::env::args_os(), &mut std::io::stdout().lock()) else {
        return ExitCode::SUCCESS;
    };
    if let Some(usage) = e.downcast_ref::<clap::Error>() {
        usage.exit();
    }
    eprintln!("error: {e:#}");
    ExitCode::from(if e.is::<apsis_cli::Violated>() { 3 } else { 1 })
}
