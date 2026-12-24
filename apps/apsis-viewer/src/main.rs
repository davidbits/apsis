//! The `apsis-viewer` binary: the native viewer's window, or one picture of it.
use apsis_viewer::gui::{self, App, picture};
use std::ffi::OsString;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    let done = match args.as_slice() {
        [] => gui::run().map_err(|error| error.to_string()),
        [flag, file, rest @ ..] if flag == "--picture" => match size(rest) {
            Some(size) => write(file, size).map_err(|error| error.to_string()),
            None => return usage(),
        },
        _ => return usage(),
    };
    match done {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("apsis-viewer: {error}");
            ExitCode::FAILURE
        }
    }
}

fn size(args: &[OsString]) -> Option<[u32; 2]> {
    let pixels = |arg: &OsString| arg.to_str()?.parse().ok();
    match args {
        [] => Some([1920, 1080]),
        [width, height] => Some([pixels(width)?, pixels(height)?]),
        _ => None,
    }
}

fn write(file: &OsString, size: [u32; 2]) -> Result<(), picture::PictureError> {
    Ok(std::fs::write(file, picture::render(&mut App::new(), size)?)?)
}

fn usage() -> ExitCode {
    eprintln!("usage: apsis-viewer [--picture <file.png> [<width> <height>]]");
    ExitCode::from(2)
}
