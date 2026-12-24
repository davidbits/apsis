//! The gate: every step must pass before a branch can merge.

use std::fs::{self, File};
use std::path::Path;
use std::process::Command;
use std::time::Instant;

use anyhow::{Result, bail};
use apsis_io::dataset;
use cargo_metadata::MetadataCommand;

use crate::{arch, log_dir};

const TAIL_LINES: usize = 40;
/// The leading steps that need no compiling: fmt, typos, markers, hooks.
const TEXT_STEPS: usize = 4;
/// The steps of the quick gate: the text steps, clippy and the tests.
const QUICK_STEPS: usize = TEXT_STEPS + 2;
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

/// How much of the gate a run takes (docs/research/retro-2026-12-24.md, proposals A and D).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Level {
    /// Text steps only: tests whose model is not written cannot compile.
    Text,
    /// The work-in-progress gate of surface code: text steps, clippy and the tests, without the slow tests.
    Quick,
    /// Every step, without the slow tests: a core worker's gate.
    Work,
    /// Every step and every test: what a merge and the batch check run.
    Full,
}

/// `packages` and every workspace crate that depends on one of them, however far up: what a change to them can
/// break. Named to cargo one by one, so that only their test programs are built.
fn rdeps(root: &Path, packages: &[String]) -> Result<Vec<String>> {
    let meta = MetadataCommand::new().current_dir(root).no_deps().exec()?;
    let mut found = packages.to_vec();
    while let Some(next) = meta.workspace_packages().into_iter().find(|p| {
        !found.contains(&p.name.to_string())
            && p.dependencies.iter().any(|d| found.contains(&d.name))
    }) {
        found.push(next.name.to_string());
    }
    Ok(found)
}

/// The gate's steps in order, each with its command line; `data` and `all` are [`data_env`]'s. With `slow`
/// false the tests run under nextest's `work` profile, which leaves out the slowest (`.config/nextest.toml`).
/// `tested` are the crates whose tests run when `dependents` is set ([`rdeps`]).
fn steps(
    packages: Option<&[String]>,
    dependents: bool,
    tested: &[String],
    data: &[String],
    all: bool,
    slow: bool,
) -> [(&'static str, Vec<String>); 10] {
    let named: Vec<&str> =
        packages.unwrap_or_default().iter().flat_map(|p| ["--package", p.as_str()]).collect();
    let scope = if packages.is_some() { named } else { vec!["--workspace"] };
    let tested: Vec<&str> = tested.iter().flat_map(|p| ["--package", p.as_str()]).collect();
    let tests = if dependents { tested } else { scope.clone() };
    // `check -p` may name a crate without a library (xtask), which has no doctests to select.
    let docs = if dependents { scope.clone() } else { vec!["--workspace"] };
    let (lint, gui) = gui(packages, dependents);
    let ignored: &[&str] = if all { &["--run-ignored", "all"] } else { &[] };
    let profile: &[&str] = if slow { &[] } else { &["--profile", "work"] };
    let data: Vec<&str> = data.iter().map(String::as_str).collect();
    let nextest = ["cargo", "nextest", "run", "--no-tests=pass"];
    let doc = ["env", "RUSTDOCFLAGS=-D warnings", "cargo", "doc", "--no-deps"];
    let line = |parts: &[&[&str]]| parts.concat().into_iter().map(str::to_owned).collect();
    [
        ("fmt", line(&[&["cargo", "fmt", "--all", "--check"]])),
        ("typos", line(&[&["typos"]])),
        ("markers", line(&[&["sh", "-c", "! git grep -nE 'TODO|FIXME|XXX' -- '*.rs' ':!xtask'"]])),
        ("hooks", line(&[&["python3", "-I", ".claude/hooks/test_guard.py"]])),
        (
            "clippy",
            line(&[&["cargo", "clippy", "--all-targets"], &scope, lint, &["--", "-D", "warnings"]]),
        ),
        ("test", line(&[&["env"], &data, &nextest, profile, &tests, gui, ignored])),
        ("doctest", line(&[&["cargo", "test", "--doc"], &docs, gui])),
        ("doc", line(&[&doc, &docs, gui])),
        ("deny", line(&[&["cargo", "deny", "check"]])),
        ("shear", line(&[&["cargo", "shear"]])),
    ]
}

/// Runs the gate as far as `level` goes, printing each step with its wall seconds.
///
/// `packages` limits clippy, doctests and docs to those crates, and the tests to them or, with `dependents`,
/// to them and every crate that depends on one: what a change to them can break. An empty list compiles nothing.
pub fn run(root: &Path, packages: Option<&[String]>, dependents: bool, level: Level) -> Result<()> {
    let (data, all) = data_env();
    let nothing = packages.is_some_and(<[String]>::is_empty);
    fs::create_dir_all(log_dir(root))?;
    arch::check(root)?;
    println!("ok   arch");
    let tested = if dependents { rdeps(root, packages.unwrap_or_default())? } else { vec![] };
    let last = match level {
        Level::Text => TEXT_STEPS,
        Level::Quick => QUICK_STEPS,
        Level::Work | Level::Full => usize::MAX,
    };
    for (i, (name, argv)) in steps(packages, dependents, &tested, &data, all, level == Level::Full)
        .into_iter()
        .enumerate()
        .take(last)
    {
        if nothing && (TEXT_STEPS..TEXT_STEPS + COMPILE_STEPS).contains(&i) {
            println!("skip {name}: no crate changed");
            continue;
        }
        let start = Instant::now();
        step(root, name, &argv.iter().map(String::as_str).collect::<Vec<_>>())?;
        println!("ok   {name} {}s", start.elapsed().as_secs());
    }
    Ok(())
}

/// The quick gate while working: formats the tree in place, then the text steps, clippy and the tests of
/// `packages` alone, without the slow tests.
pub fn quick(root: &Path, packages: Option<&[String]>) -> Result<()> {
    fs::create_dir_all(log_dir(root))?;
    step(root, "fmt", &["cargo", "fmt", "--all"])?;
    run(root, packages, false, Level::Quick)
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

/// Builds the viewer and opens it as `xtask/viewer.sh` does: only in a hidden workspace, never focused,
/// closed afterwards (the user's rule for every window). A picture needs no window, so the viewer runs as it is.
pub fn viewer(root: &Path, args: &[String]) -> Result<()> {
    step(
        root,
        "viewer-build",
        &[&["cargo", "build", "--package", "apsis-viewer"], &GUI[..]].concat(),
    )?;
    let picture = args.first().is_some_and(|a| a == "--picture");
    let run: &[&str] =
        if picture { &["target/debug/apsis-viewer"] } else { &["sh", "xtask/viewer.sh"] };
    let argv: Vec<&str> = run.iter().copied().chain(args.iter().map(String::as_str)).collect();
    step(root, "viewer", &argv)?;
    if picture {
        println!("ok   viewer: picture written, no window");
    } else {
        println!("ok   viewer: opened hidden, not focused, closed (target/xtask/viewer-app.log)");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The command lines of clippy, test, doctest and doc.
    fn compile(packages: Option<&[&str]>, dependents: bool) -> [String; 4] {
        let packages: Option<Vec<String>> =
            packages.map(|p| p.iter().map(|&p| p.to_owned()).collect());
        let tested = packages.clone().unwrap_or_default();
        let all = steps(packages.as_deref(), dependents, &tested, &[], false, true);
        [0, 1, 2, 3].map(|i| all[TEXT_STEPS + i].1.join(" "))
    }

    #[test]
    fn every_compile_step_builds_the_interface_for_the_workspace_and_for_the_viewer() {
        let cases: [(Option<&[&str]>, bool); 3] = [
            (None, false),
            (Some(&["apsis-viewer"]), false),
            (Some(&["apsis-core", "apsis-viewer"]), true),
        ];
        for (packages, dependents) in cases {
            for line in compile(packages, dependents) {
                assert_eq!(line.matches("--features apsis-viewer/gui").count(), 1, "{line}");
            }
        }
    }

    #[test]
    fn clippy_alone_takes_the_viewer_when_a_branch_changed_a_crate_below_it() {
        let [clippy, rest @ ..] = compile(Some(&["apsis-cli", "apsis-core"]), true);
        let viewer =
            "--package apsis-core --package apsis-viewer --features apsis-viewer/gui -- -D";
        assert!(clippy.ends_with(&format!("{viewer} warnings")), "{clippy}");
        assert!(rest.iter().all(|line| !line.contains("apsis-viewer")), "{rest:?}");
    }

    #[test]
    fn only_a_gate_short_of_full_leaves_the_slow_tests_out() {
        let test = |slow| steps(None, false, &[], &[], false, slow)[TEXT_STEPS + 1].1.join(" ");
        assert!(test(false).contains("nextest run --no-tests=pass --profile work --workspace"));
        assert!(!test(true).contains("--profile"));
    }

    #[test]
    fn dependents_are_found_through_every_layer_and_a_leaf_has_none() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().expect("xtask has a parent");
        let of = |name: &str| rdeps(root, &[name.to_owned()]).expect("metadata reads");
        assert_eq!(of("apsis-viewer"), ["apsis-viewer"]);
        let mut core = of("apsis-core");
        core.sort();
        let all = [
            "apsis-cli",
            "apsis-core",
            "apsis-io",
            "apsis-net",
            "apsis-sim",
            "apsis-viewer",
            "xtask",
        ];
        assert_eq!(core, all);
        let tests =
            steps(None, true, &of("apsis-viewer"), &[], false, true)[TEXT_STEPS + 1].1.join(" ");
        assert!(tests.contains("--no-tests=pass --package apsis-viewer"), "{tests}");
        assert!(!tests.contains("--workspace"), "{tests}");
    }

    #[test]
    fn the_quick_gate_ends_with_the_tests() {
        assert_eq!(steps(None, false, &[], &[], false, false)[QUICK_STEPS - 1].0, "test");
    }

    #[test]
    fn no_step_builds_the_interface_for_the_cli_alone_for_no_crate_or_for_a_named_check() {
        let cases: [(&[&str], bool); 3] =
            [(&["apsis-cli"], true), (&[], true), (&["apsis-core"], false)];
        for (packages, dependents) in cases {
            for line in compile(Some(packages), dependents) {
                assert!(!line.contains("apsis-viewer"), "{line}");
            }
        }
    }
}
