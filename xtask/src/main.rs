//! Development automation: the verification gate and the task merge train.

mod arch;
mod check;
mod fetch;
mod task;

use std::path::{Path, PathBuf};
use std::process::Command;

use anyhow::{Context, Result, bail};
use clap::Parser;

#[derive(Parser)]
enum Cli {
    /// Run the gate. Prints one line per step; full logs go to target/xtask/.
    Check {
        /// Limit clippy and tests to one crate.
        #[arg(short, long)]
        package: Option<String>,
    },
    /// The quick gate while working: format in place, then typos, clippy and the tests of one crate without
    /// the slow tests. No doctests, docs, licences or dependents: `verify` and the merge run what it skips.
    Quick {
        /// The crate; without it, the crates the branch and the working tree changed against `main`.
        #[arg(short, long)]
        package: Option<String>,
    },
    /// Download the pinned datasets that are absent from the cache or fail verification.
    Fetch,
    /// Reject a staged commit that adds too many Rust lines or leaves the task's owned paths.
    Staged,
    /// Verify the current task branch: scope, size, commit messages, clean tree, then the gate on the crates
    /// it changed and the crates that depend on them.
    Verify {
        /// Skip the gate: the merge of a stack runs it once, on the top branch.
        #[arg(long)]
        no_gate: bool,
        /// Every step and every test, as the merge runs it.
        #[arg(long)]
        full: bool,
    },
    /// Mutation-test the Rust code changed on the current task branch.
    Mutants {
        /// Mutate only what changed after this commit: the tip the last full run tested.
        since: Option<String>,
    },
    /// Build the viewer with its interface and open its window in a hidden Hyprland workspace, where it
    /// never shows and never takes focus; report where it opened, then close it. With `--picture <file.png>`
    /// first (then `--size <width> <height>` if wanted), write a picture of the interface instead: no window.
    Viewer {
        /// Arguments for the viewer.
        #[arg(trailing_var_arg = true, allow_hyphen_values = true)]
        args: Vec<String>,
    },
    /// Rebase a task branch (and the test task it is stacked on) onto main, verify, fast-forward, clean up.
    Merge { id: String },
}

fn main() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().context("xtask has no parent")?;
    match Cli::parse() {
        Cli::Check { package } => {
            check::run(root, package.map(|p| vec![p]).as_deref(), false, check::Level::Full)
        }
        Cli::Quick { package } => task::quick(root, package),
        Cli::Fetch => fetch::run(),
        Cli::Staged => task::staged(root),
        Cli::Verify { no_gate, full } => task::verify(root, no_gate, full),
        Cli::Mutants { since } => task::mutants(root, since.as_deref()),
        Cli::Viewer { args } => check::viewer(root, &args),
        Cli::Merge { id } => task::merge(root, &id),
    }
}

/// Runs `git` in `dir` and returns its trimmed stdout.
fn git(dir: &Path, args: &[&str]) -> Result<String> {
    let out = Command::new("git").current_dir(dir).args(args).output()?;
    if !out.status.success() {
        bail!("git {}: {}", args.join(" "), String::from_utf8_lossy(&out.stderr).trim());
    }
    Ok(String::from_utf8(out.stdout)?.trim().to_owned())
}

fn log_dir(root: &Path) -> PathBuf {
    root.join("target/xtask")
}
