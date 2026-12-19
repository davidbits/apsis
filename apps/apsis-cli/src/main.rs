//! The `apsis` binary: a thin shell over [`apsis_cli::execute`].
use std::process::ExitCode;

fn main() -> ExitCode {
    let Err(e) = apsis_cli::execute(std::env::args_os(), &mut std::io::stdout().lock()) else {
        return ExitCode::SUCCESS;
    };
    if let Some(usage) = e.downcast_ref::<clap::Error>() {
        usage.exit();
    }
    if let Some(violated) = e.downcast_ref::<apsis_cli::Violated>() {
        eprintln!("error: {violated}");
        return ExitCode::from(3);
    }
    eprintln!("error: {e:#}");
    ExitCode::from(1)
}
