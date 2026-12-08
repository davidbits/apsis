//! Task branches: scope and size verification, and the merge train.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use anyhow::{Context, Result, bail, ensure};
use globset::{Glob, GlobSetBuilder};
use serde::Deserialize;

use crate::{check, git, log_dir};

const MAX_COMMIT_LINES: usize = 300;

/// The machine-checked part of a task contract in `tasks/<id>.toml`.
#[derive(Deserialize)]
struct Task {
    owns: Vec<String>,
    max_lines: usize,
    /// The test task this model task is stacked on: `task/<tests>` is its base and merges with it.
    tests: Option<String>,
}

fn load(dir: &Path, id: &str) -> Result<Task> {
    let path = dir.join(format!("tasks/{id}.toml"));
    let text = fs::read_to_string(&path).with_context(|| format!("no {}", path.display()))?;
    Ok(toml::from_str(&text)?)
}

/// Whether an open model task is stacked on `id`: until it is done, the tests of `id` cannot compile.
fn awaits_model(dir: &Path, id: &str) -> Result<bool> {
    for entry in fs::read_dir(dir.join("tasks"))? {
        let task: Task = toml::from_str(&fs::read_to_string(entry?.path())?)?;
        if task.tests.as_deref() == Some(id) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Sums the Rust lines added by a `git diff --numstat` selection.
fn added_rust_lines(dir: &Path, selection: &[&str]) -> Result<usize> {
    let numstat = git(dir, &[&["diff", "--numstat"], selection, &["--", "*.rs"]].concat())?;
    Ok(numstat.lines().filter_map(|l| l.split_whitespace().next()?.parse::<usize>().ok()).sum())
}

pub fn staged(root: &Path) -> Result<()> {
    let added = added_rust_lines(root, &["--cached"])?;
    ensure!(
        added <= MAX_COMMIT_LINES,
        "FAIL size: commit adds {added} Rust lines (limit {MAX_COMMIT_LINES}). Split it into atomic commits."
    );
    Ok(())
}

pub fn verify(dir: &Path) -> Result<()> {
    let branch = git(dir, &["branch", "--show-current"])?;
    let id = branch
        .strip_prefix("task/")
        .with_context(|| format!("`{branch}` is not a task/<id> branch"))?;
    let task = load(dir, id)?;
    let base =
        task.tests.as_ref().map_or_else(|| "main".to_owned(), |tests| format!("task/{tests}"));

    let dirty = git(dir, &["status", "--porcelain"])?;
    ensure!(dirty.is_empty(), "FAIL clean: commit or discard these changes:\n{dirty}");

    let mut owns = GlobSetBuilder::new();
    for pattern in &task.owns {
        owns.add(Glob::new(pattern)?);
    }
    let owns = owns.build()?;
    let changed = git(dir, &["diff", "--name-only", &format!("{base}...HEAD")])?;
    let stray: Vec<&str> =
        changed.lines().filter(|f| *f != "Cargo.lock" && !owns.is_match(f)).collect();
    ensure!(
        stray.is_empty(),
        "FAIL scope: outside the paths owned by task {id} ({:?}): {stray:?}. \
         Revert those changes and report the need to the lead.",
        task.owns
    );

    let added = added_rust_lines(dir, &[&format!("{base}...HEAD")])?;
    ensure!(
        added <= task.max_lines,
        "FAIL size: branch adds {added} Rust lines (task limit {}). Simplify, or ask the lead to split the task.",
        task.max_lines
    );

    let lint = Command::new("committed").arg(format!("{base}..HEAD")).current_dir(dir).output()?;
    ensure!(lint.status.success(), "FAIL commits:\n{}", String::from_utf8_lossy(&lint.stdout));

    check::run(dir, None, !awaits_model(dir, id)?)
}

/// Mutates the Rust code this branch changed; fails if the tests miss a mutant.
pub fn mutants(dir: &Path) -> Result<()> {
    let out = log_dir(dir);
    fs::create_dir_all(&out)?;
    let diff = out.join("branch.diff");
    fs::write(&diff, git(dir, &["diff", "main...HEAD"])? + "\n")?;
    let (diff, output) = (diff.to_string_lossy(), out.to_string_lossy());
    check::step(
        dir,
        "mutants",
        &["cargo", "mutants", "--no-shuffle", "--in-diff", &diff, "--output", &output],
    )?;
    // The counts are the evidence a worker reports: `N mutants tested: ... caught, ... unviable`.
    let log = fs::read_to_string(out.join("mutants.log"))?;
    println!("{}", log.lines().last().unwrap_or_default());
    Ok(())
}

/// Lands `id` on `main`, after the test task it is stacked on, if any.
pub fn merge(root: &Path, id: &str) -> Result<()> {
    ensure!(
        git(root, &["branch", "--show-current"])? == "main",
        "run merge from the main checkout"
    );
    let stack: Vec<String> = load(root, id)?.tests.into_iter().chain([id.to_owned()]).collect();
    let mut base = "main".to_owned();
    let mut worktrees = Vec::new();
    for id in &stack {
        let branch = format!("task/{id}");
        let worktree = worktree_of(root, &branch)?;
        if let Err(conflict) = git(&worktree, &["rebase", &base]) {
            git(&worktree, &["rebase", "--abort"])?;
            bail!(
                "FAIL rebase: {conflict}\nSend {branch} back to its worker to rebase onto {base}."
            );
        }
        verify(&worktree)?;
        worktrees.push(worktree);
        base = branch;
    }
    git(root, &["merge", "--ff-only", &base])?;

    for (id, worktree) in stack.iter().zip(&worktrees) {
        let worktree = worktree.to_str().context("worktree path is not UTF-8")?;
        let _ = git(root, &["worktree", "unlock", worktree]);
        git(root, &["worktree", "remove", worktree])?;
        git(root, &["branch", "-d", &format!("task/{id}")])?;
        git(root, &["rm", "--quiet", &format!("tasks/{id}.toml")])?;
    }
    // Claude Code leaves one `worktree-agent-*` branch per subagent worktree.
    for stale in git(root, &["branch", "--merged", "main", "--list", "worktree-agent-*"])?.lines() {
        git(root, &["branch", "-d", stale.trim()])?;
    }
    let ids = stack.join(" and ");
    git(root, &["commit", "--quiet", "-m", &format!("chore(tasks): close {ids}")])?;
    println!("merged {ids}");
    Ok(())
}

/// Finds the worktree that has `branch` checked out.
fn worktree_of(root: &Path, branch: &str) -> Result<PathBuf> {
    let list = git(root, &["worktree", "list", "--porcelain"])?;
    list.split("\n\n")
        .find(|entry| entry.lines().any(|l| l.strip_prefix("branch refs/heads/") == Some(branch)))
        .and_then(|entry| entry.lines().next()?.strip_prefix("worktree "))
        .map(PathBuf::from)
        .with_context(|| format!("no worktree has {branch} checked out"))
}
