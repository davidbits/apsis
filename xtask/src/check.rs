//! The gate: every step must pass before a branch can merge.

use std::fs::{self, File};
use std::path::Path;
use std::process::Command;

use anyhow::{Result, bail};

use crate::{arch, log_dir};

const TAIL_LINES: usize = 40;
/// The leading steps that need no compiling: fmt, typos, markers.
const TEXT_STEPS: usize = 3;

/// Runs the gate; with `compiles` false, only the steps a branch of not yet compilable tests can pass.
pub fn run(root: &Path, package: Option<&str>, compiles: bool) -> Result<()> {
    let scope = package.map_or_else(|| vec!["--workspace"], |p| vec!["--package", p]);
    let steps: [(&str, Vec<&str>); 9] = [
        ("fmt", vec!["cargo", "fmt", "--all", "--check"]),
        ("typos", vec!["typos"]),
        ("markers", vec!["sh", "-c", "! git grep -nE 'TODO|FIXME|XXX' -- '*.rs' ':!xtask'"]),
        (
            "clippy",
            [&["cargo", "clippy", "--all-targets"], &scope[..], &["--", "-D", "warnings"]].concat(),
        ),
        ("test", [&["cargo", "nextest", "run", "--no-tests=pass"], &scope[..]].concat()),
        ("doctest", vec!["cargo", "test", "--doc", "--workspace"]),
        (
            "doc",
            vec!["env", "RUSTDOCFLAGS=-D warnings", "cargo", "doc", "--no-deps", "--workspace"],
        ),
        ("deny", vec!["cargo", "deny", "check"]),
        ("shear", vec!["cargo", "shear"]),
    ];
    fs::create_dir_all(log_dir(root))?;
    arch::check(root)?;
    println!("ok   arch");
    for (name, argv) in steps.into_iter().take(if compiles { usize::MAX } else { TEXT_STEPS }) {
        step(root, name, &argv)?;
        println!("ok   {name}");
    }
    Ok(())
}

/// Runs one step with output captured to its log; on failure prints the log tail.
pub fn step(root: &Path, name: &str, argv: &[&str]) -> Result<()> {
    let log = log_dir(root).join(format!("{name}.log"));
    let wrap = std::env::var("XTASK_WRAP").unwrap_or_default();
    let mut argv = wrap.split_whitespace().chain(argv.iter().copied());
    let file = File::create(&log)?;
    let status = Command::new(argv.next().expect("argv is never empty"))
        .args(argv)
        .current_dir(root)
        .stdout(file.try_clone()?)
        .stderr(file)
        .status()?;
    if status.success() {
        return Ok(());
    }
    let text = fs::read_to_string(&log)?;
    let lines: Vec<&str> = text.lines().collect();
    let tail = lines[lines.len().saturating_sub(TAIL_LINES)..].join("\n");
    bail!("FAIL {name} (full log: {})\n{tail}", log.display())
}
