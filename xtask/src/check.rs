//! The gate: every step must pass before a branch can merge.

use std::fs::{self, File};
use std::path::Path;
use std::process::Command;

use anyhow::{Result, bail};
use apsis_io::dataset;

use crate::{arch, log_dir};

const TAIL_LINES: usize = 40;
/// The leading steps that need no compiling: fmt, typos, markers.
const TEXT_STEPS: usize = 3;
/// The steps after them that compile crates: clippy, test, doctest, doc.
const COMPILE_STEPS: usize = 4;

/// Runs the gate; with `compiles` false, only the steps a branch of not yet compilable tests can pass.
///
/// `packages` limits clippy, doctests and docs to those crates, and the tests to them or, with `dependents`,
/// to them and every crate that depends on one: what a change to them can break. An empty list compiles nothing.
pub fn run(
    root: &Path,
    packages: Option<&[String]>,
    dependents: bool,
    compiles: bool,
) -> Result<()> {
    let named: Vec<&str> =
        packages.unwrap_or_default().iter().flat_map(|p| ["--package", p.as_str()]).collect();
    let scope = if packages.is_some() { named } else { vec!["--workspace"] };
    let filter = packages.unwrap_or_default().iter().map(|p| format!("rdeps(={p})"));
    let filter = filter.collect::<Vec<_>>().join(" + ");
    let tests = if dependents { vec!["--workspace", "-E", &filter] } else { scope.clone() };
    // `check -p` may name a crate without a library (xtask), which has no doctests to select.
    let docs = if dependents { scope.clone() } else { vec!["--workspace"] };
    let (data, all) = data_env();
    let ignored: &[&str] = if all { &["--run-ignored", "all"] } else { &[] };
    let data: Vec<&str> = data.iter().map(String::as_str).collect();
    let steps: [(&str, Vec<&str>); 9] = [
        ("fmt", vec!["cargo", "fmt", "--all", "--check"]),
        ("typos", vec!["typos"]),
        ("markers", vec!["sh", "-c", "! git grep -nE 'TODO|FIXME|XXX' -- '*.rs' ':!xtask'"]),
        (
            "clippy",
            [&["cargo", "clippy", "--all-targets"], &scope[..], &["--", "-D", "warnings"]].concat(),
        ),
        (
            "test",
            [
                &["env"],
                &data[..],
                &["cargo", "nextest", "run", "--no-tests=pass"],
                &tests[..],
                ignored,
            ]
            .concat(),
        ),
        ("doctest", [&["cargo", "test", "--doc"], &docs[..]].concat()),
        (
            "doc",
            [&["env", "RUSTDOCFLAGS=-D warnings", "cargo", "doc", "--no-deps"], &docs[..]].concat(),
        ),
        ("deny", vec!["cargo", "deny", "check"]),
        ("shear", vec!["cargo", "shear"]),
    ];
    let nothing = packages.is_some_and(<[String]>::is_empty);
    fs::create_dir_all(log_dir(root))?;
    arch::check(root)?;
    println!("ok   arch");
    for (i, (name, argv)) in
        steps.into_iter().enumerate().take(if compiles { usize::MAX } else { TEXT_STEPS })
    {
        if nothing && (TEXT_STEPS..TEXT_STEPS + COMPILE_STEPS).contains(&i) {
            println!("skip {name}: no crate changed");
            continue;
        }
        step(root, name, &argv)?;
        println!("ok   {name}");
    }
    Ok(())
}

/// `APSIS_DATASET_<NAME>=<path>` for each verified dataset, and whether none is missing, in which case
/// the data tests run (ADR 0007).
pub fn data_env() -> (Vec<String>, bool) {
    let (mut env, mut missing) = (Vec::new(), Vec::new());
    for name in dataset::manifest().into_keys() {
        match dataset::locate(&name) {
            Ok(path) => {
                env.push(format!("APSIS_DATASET_{}={}", name.to_uppercase(), path.display()));
            }
            Err(_) => missing.push(name),
        }
    }
    if !missing.is_empty() {
        println!("skip data: {} missing (cargo xtask fetch)", missing.join(", "));
    }
    (env, missing.is_empty())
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
