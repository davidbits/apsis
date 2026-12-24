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
/// Builds the viewer's interface, which is off by default (ADR 0058 item 3).
pub const GUI: [&str; 2] = ["--features", "apsis-viewer/gui"];
const VIEWER: [&str; 4] = ["--package", "apsis-viewer", GUI[0], GUI[1]];

/// What clippy, then every other compile step, adds for the viewer's interface (ADR 0058 item 3): every step
/// has it when the viewer or the whole workspace is in scope; clippy alone also takes the viewer with it
/// when a branch changed a crate the viewer may use, so an API change that breaks the interface cannot merge.
fn gui(
    packages: Option<&[String]>,
    dependents: bool,
) -> (&'static [&'static str], &'static [&'static str]) {
    match packages {
        Some(p) if !p.iter().any(|p| p == VIEWER[1]) => {
            (if dependents && p.iter().any(|p| p != "apsis-cli") { &VIEWER } else { &[] }, &[])
        }
        _ => (&GUI, &GUI),
    }
}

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
    let (lint, gui) = gui(packages, dependents);
    let (data, all) = data_env();
    let ignored: &[&str] = if all { &["--run-ignored", "all"] } else { &[] };
    let data: Vec<&str> = data.iter().map(String::as_str).collect();
    let steps: [(&str, Vec<&str>); 9] = [
        ("fmt", vec!["cargo", "fmt", "--all", "--check"]),
        ("typos", vec!["typos"]),
        ("markers", vec!["sh", "-c", "! git grep -nE 'TODO|FIXME|XXX' -- '*.rs' ':!xtask'"]),
        (
            "clippy",
            [&["cargo", "clippy", "--all-targets"], &scope[..], lint, &["--", "-D", "warnings"]]
                .concat(),
        ),
        (
            "test",
            [
                &["env"],
                &data[..],
                &["cargo", "nextest", "run", "--no-tests=pass"],
                &tests[..],
                gui,
                ignored,
            ]
            .concat(),
        ),
        ("doctest", [&["cargo", "test", "--doc"], &docs[..], gui].concat()),
        (
            "doc",
            [&["env", "RUSTDOCFLAGS=-D warnings", "cargo", "doc", "--no-deps"], &docs[..], gui]
                .concat(),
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

/// Builds the viewer and opens it in the hidden workspace `special:apsis` (the user's rule for every window:
/// never shown, never focused, closed after); fails if no window opens or one opens anywhere else.
pub fn viewer(root: &Path, args: &[String]) -> Result<()> {
    step(
        root,
        "viewer-build",
        &[&["cargo", "build", "--package", "apsis-viewer"], &GUI[..]].concat(),
    )?;
    let (dir, bin) = (log_dir(root), root.join("target/debug/apsis-viewer"));
    let (script, log) = (dir.join("viewer.sh"), dir.join("viewer-app.log"));
    let run =
        format!("#!/bin/sh\nexec {} {} > {} 2>&1\n", bin.display(), args.join(" "), log.display());
    fs::write(&script, run)?;
    // Hyprland with a Lua configuration takes the workspace rule in this form only (spike C).
    let exec = format!(
        "hyprctl dispatch 'hl.dsp.exec_cmd(\"sh {}\", {{ workspace = \"special:apsis silent\" }})'",
        script.display()
    );
    // Half a second apart, for 30 s: the first workspace seen decides.
    let seen = "for i in $(seq 60); do \
        w=$(hyprctl clients -j | jq -r '.[] | select(.class == \"apsis-viewer\") | .workspace.name'); \
        [ -n \"$w\" ] && break; sleep 0.5; done; pkill -x apsis-viewer; echo \"window: ${w:-none}\"; \
        [ \"$w\" = special:apsis ]";
    step(root, "viewer", &["sh", "-c", &format!("{exec} && {seen}")])?;
    println!("ok   viewer: opened in special:apsis and closed ({})", log.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn of(
        packages: &[&str],
        dependents: bool,
    ) -> (&'static [&'static str], &'static [&'static str]) {
        let packages: Vec<String> = packages.iter().map(|&p| p.to_owned()).collect();
        gui(Some(&packages), dependents)
    }

    #[test]
    fn gui_is_built_by_every_step_for_the_workspace_and_for_the_viewer() {
        let every: (&[&str], &[&str]) = (&GUI, &GUI);
        assert_eq!(gui(None, false), every);
        assert_eq!(of(&["apsis-viewer"], false), every);
        assert_eq!(of(&["apsis-core", "apsis-viewer"], true), every);
    }

    #[test]
    fn gui_is_linted_alone_when_a_branch_changed_a_crate_below_the_viewer() {
        assert_eq!(of(&["apsis-cli", "apsis-core"], true), (&VIEWER[..], &[][..]));
    }

    #[test]
    fn gui_is_left_out_for_the_cli_alone_for_no_crate_and_for_a_named_check() {
        let none: (&[&str], &[&str]) = (&[], &[]);
        assert_eq!(of(&["apsis-cli"], true), none);
        assert_eq!(of(&[], true), none);
        assert_eq!(of(&["apsis-core"], false), none);
    }
}
