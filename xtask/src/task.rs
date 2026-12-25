//! Task branches: scope and size verification, and the merge train.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use anyhow::{Context, Result, bail, ensure};
use globset::{Glob, GlobSetBuilder};
use serde::Deserialize;

use crate::{check, git, log_dir};

const MAX_COMMIT_LINES: usize = 300;
/// Where a surface task may change files: the viewer, the documents, and the workspace's dependency list.
const SURFACE: [&str; 5] = ["apps/apsis-viewer/", "docs/", "tasks/", "Cargo.toml", "Cargo.lock"];

/// How a task is checked (docs/research/retro-2026-12-24.md, proposal A).
#[derive(Deserialize, Default, Clone, Copy, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
enum Tier {
    /// Physics, numerics, determinism, carried state, wire and file formats: the whole loop.
    #[default]
    Core,
    /// The viewer: the quick gate while working, the crate's whole gate at the merge, review in batches.
    Surface,
}

/// The machine-checked part of a task contract in `tasks/<id>.toml`.
#[derive(Deserialize)]
struct Task {
    owns: Vec<String>,
    /// A limit on the Rust lines the branch adds; without it the worker reports the figure.
    max_lines: Option<usize>,
    #[serde(default)]
    tier: Tier,
    /// The test task this model task is stacked on: `task/<tests>` is its base and merges with it.
    tests: Option<String>,
}

fn load(dir: &Path, id: &str) -> Result<Task> {
    let path = dir.join(format!("tasks/{id}.toml"));
    let text = fs::read_to_string(&path).with_context(|| format!("no {}", path.display()))?;
    Ok(toml::from_str(&text)?)
}

/// The open model task stacked on `id`, if any: until it is done, the tests of `id` cannot run.
fn model_of(dir: &Path, id: &str) -> Result<Option<String>> {
    for entry in fs::read_dir(dir.join("tasks"))? {
        let path = entry?.path();
        if path.extension().is_some_and(|e| e == "toml") {
            let task: Task = toml::from_str(&fs::read_to_string(&path)?)?;
            if task.tests.as_deref() == Some(id) {
                return Ok(path.file_stem().map(|stem| stem.to_string_lossy().into_owned()));
            }
        }
    }
    Ok(None)
}

/// Fails if any of the `changed` files is outside the paths the task owns.
fn in_scope(id: &str, task: &Task, changed: &str) -> Result<()> {
    let mut owns = GlobSetBuilder::new();
    for pattern in &task.owns {
        owns.add(Glob::new(pattern)?);
    }
    let owns = owns.build()?;
    let stray: Vec<&str> =
        changed.lines().filter(|f| *f != "Cargo.lock" && !owns.is_match(f)).collect();
    ensure!(
        stray.is_empty(),
        "FAIL scope: outside the paths owned by task {id} ({:?}): {stray:?}. \
         Revert those changes and report the need to the lead.",
        task.owns
    );
    Ok(())
}

/// Lints tests whose model is not written yet, against the model's stub: the files under
/// `tasks/<model>.stub/` are laid over the tree for the clippy run and then taken away again.
fn lint_against_stub(dir: &Path, model: &str) -> Result<()> {
    let stub = format!("tasks/{model}.stub/");
    let files = git(dir, &["ls-files", &stub])?;
    ensure!(
        !files.is_empty(),
        "FAIL stub: {stub} is missing. The lead commits the model's signatures there so these tests can be linted."
    );
    let overlaid: Vec<&str> = files.lines().filter_map(|f| f.strip_prefix(&stub)).collect();
    for file in &overlaid {
        let target = dir.join(file);
        fs::create_dir_all(target.parent().context("stub file has no parent")?)?;
        fs::copy(dir.join(&stub).join(file), target)?;
    }
    let lint = check::step(
        dir,
        "clippy",
        &[
            &["cargo", "clippy", "--all-targets", "--workspace"],
            &check::GUI[..],
            &["--", "-D", "warnings"],
        ]
        .concat(),
    );
    for file in overlaid.iter().copied().chain(["Cargo.lock"]) {
        if git(dir, &["checkout", "HEAD", "--", file]).is_err() {
            fs::remove_file(dir.join(file))?;
        }
    }
    lint?;
    println!("ok   clippy (tests against the stub of {model})");
    Ok(())
}

/// Sums the Rust lines added by a `git diff --numstat` selection; a stub under `tasks/` is a copy, not counted.
fn added_rust_lines(dir: &Path, selection: &[&str]) -> Result<usize> {
    let paths = ["--", "*.rs", ":(exclude)tasks/"];
    let numstat = git(dir, &[&["diff", "--numstat"], selection, &paths[..]].concat())?;
    Ok(numstat.lines().filter_map(|l| l.split_whitespace().next()?.parse::<usize>().ok()).sum())
}

/// The owned paths in a directory the tree lacks: a mistyped path blocks its worker. A new directory is
/// owned whole, by a pattern that ends in `/*` or `/**`.
fn lost<'a>(root: &Path, owns: &'a [String]) -> Vec<&'a String> {
    let wild =
        |c: &std::path::Component| c.as_os_str().to_string_lossy().contains(['*', '?', '[', '{']);
    let new = |p: &str| p.ends_with("/*") || p.ends_with("/**");
    let dir = |p: &str| {
        let parent = Path::new(p).parent().unwrap_or(Path::new(""));
        root.join(parent.components().take_while(|c| !wild(c)).collect::<PathBuf>()).is_dir()
    };
    owns.iter().filter(|p| !new(p) && !dir(p)).collect()
}

fn owned_dirs_exist(root: &Path, contract: &str) -> Result<()> {
    let task: Task = toml::from_str(&fs::read_to_string(root.join(contract))?)?;
    let lost = lost(root, &task.owns);
    ensure!(
        lost.is_empty(),
        "FAIL contract: {contract} owns paths in no directory of the tree: {lost:?}. \
         Correct the path; a new directory is owned as `<new directory>/**`."
    );
    Ok(())
}

pub fn staged(root: &Path) -> Result<()> {
    let contracts =
        ["diff", "--cached", "--name-only", "--diff-filter=AM", "--", ":(glob)tasks/*.toml"];
    for contract in git(root, &contracts)?.lines() {
        owned_dirs_exist(root, contract)?;
    }
    let branch = git(root, &["branch", "--show-current"])?;
    let task = branch.strip_prefix("task/").map(|id| Ok::<_, anyhow::Error>((id, load(root, id)?)));
    let task = task.transpose()?;
    let added = added_rust_lines(root, &["--cached"])?;
    // A surface step is one visible result: a new panel is one commit, whatever its length.
    ensure!(
        added <= MAX_COMMIT_LINES || task.as_ref().is_some_and(|(_, t)| t.tier == Tier::Surface),
        "FAIL size: commit adds {added} Rust lines (limit {MAX_COMMIT_LINES}). Split it into atomic commits."
    );
    // A commit is the one place every edit passes through, whichever tool made it.
    if let Some((id, task)) = task {
        in_scope(id, &task, &git(root, &["diff", "--cached", "--name-only"])?)?;
    }
    Ok(())
}

/// The quick gate on `package`, or on the crates the branch and the working tree changed against `main`.
pub fn quick(dir: &Path, package: Option<String>) -> Result<()> {
    let crates = if let Some(package) = package {
        Some(vec![package])
    } else {
        let untracked = git(dir, &["ls-files", "--others", "--exclude-standard"])?;
        affected(&(git(dir, &["diff", "--name-only", "main"])? + "\n" + &untracked), false)
    };
    check::quick(dir, crates.as_deref())
}

pub fn verify(dir: &Path, no_gate: bool, full: bool) -> Result<()> {
    let branch = git(dir, &["branch", "--show-current"])?;
    let id = branch
        .strip_prefix("task/")
        .with_context(|| format!("`{branch}` is not a task/<id> branch"))?;
    let task = load(dir, id)?;
    let base =
        task.tests.as_ref().map_or_else(|| "main".to_owned(), |tests| format!("task/{tests}"));

    crate::fetch::run()?;
    let dirty = git(dir, &["status", "--porcelain"])?;
    ensure!(dirty.is_empty(), "FAIL clean: commit or discard these changes:\n{dirty}");

    let changed = git(dir, &["diff", "--name-only", &format!("{base}...HEAD")])?;
    in_scope(id, &task, &changed)?;
    let surface = task.tier == Tier::Surface;
    let core: Vec<&str> =
        changed.lines().filter(|f| !SURFACE.iter().any(|s| f.starts_with(s))).collect();
    ensure!(
        !surface || core.is_empty(),
        "FAIL tier: a surface task changed {core:?}. Revert them and report the need to the lead: \
         code outside the viewer takes a core contract."
    );

    let added = added_rust_lines(dir, &[&format!("{base}...HEAD")])?;
    println!("ok   size: the branch adds {added} Rust lines");
    if let Some(max) = task.max_lines {
        ensure!(
            added <= max,
            "FAIL size: branch adds {added} Rust lines (task limit {max}). Simplify, or ask the lead to split the task."
        );
    }

    let lint = Command::new("committed").arg(format!("{base}..HEAD")).current_dir(dir).output()?;
    ensure!(lint.status.success(), "FAIL commits:\n{}", String::from_utf8_lossy(&lint.stdout));

    if no_gate {
        return Ok(());
    }
    match model_of(dir, id)? {
        None => gate(dir, surface, full),
        Some(model) => {
            check::run(dir, None, false, check::Level::Text)?;
            // `cargo fmt --all` skips a test file whose crate the model task has yet to create.
            let changed =
                git(dir, &["diff", "--name-only", &format!("{base}...HEAD"), "--", "*.rs"])?;
            let rustfmt = ["rustfmt", "--check", "--edition", "2024"];
            check::step(
                dir,
                "fmt",
                &[&rustfmt[..], &changed.lines().collect::<Vec<_>>()].concat(),
            )?;
            lint_against_stub(dir, &model)
        }
    }
}

/// Runs the gate on the crates the branch changed, unless it passed at this commit and level already: the
/// stop hook and the merge ask again for a commit the worker has just proven (docs/research/dev-cpu.md, change 1).
fn gate(dir: &Path, surface: bool, full: bool) -> Result<()> {
    let level = match (full, surface) {
        (true, _) => check::Level::Full,
        (false, true) => check::Level::Quick,
        (false, false) => check::Level::Work,
    };
    // One stamp per level; the full gate proves what the lesser ones do.
    let stamp = |level: check::Level| log_dir(dir).join(format!("verified.{level:?}"));
    let state = format!("{} data={}", git(dir, &["rev-parse", "HEAD"])?, check::data_env().1);
    fs::create_dir_all(log_dir(dir))?;
    if [level, check::Level::Full]
        .iter()
        .any(|&l| fs::read_to_string(stamp(l)).is_ok_and(|s| s == state))
    {
        println!("ok   gate: passed already at {state}");
        return Ok(());
    }
    // New packages only leave every other crate's build as it was; the batch check runs them all.
    let manifest = ["diff", "--numstat", "main...HEAD", "--", "Cargo.toml", "Cargo.lock"];
    let grown =
        surface && git(dir, &manifest)?.lines().all(|l| l.split_whitespace().nth(1) == Some("0"));
    let crates = affected(&git(dir, &["diff", "--name-only", "main...HEAD"])?, grown);
    let dependents = crates.is_some() && level != check::Level::Quick;
    check::run(dir, crates.as_deref(), dependents, level)?;
    Ok(fs::write(stamp(level), state)?)
}

/// The crates `changed` touches, or `None` when a path outside the crates, the docs and the contracts
/// changed (the workspace manifest, a scenario, the tooling), which any crate may read. With `manifest`
/// the workspace manifest and its lock file do not count: the caller has seen they only gained lines.
fn affected(changed: &str, manifest: bool) -> Option<Vec<String>> {
    let mut crates = vec![];
    for path in changed.lines() {
        let mut parts = path.split('/');
        match (parts.next(), parts.next()) {
            (Some("crates" | "apps"), Some(name)) if !crates.iter().any(|c| c == name) => {
                crates.push(name.to_owned());
            }
            (Some("crates" | "apps" | "docs" | "tasks"), _) => {}
            (Some("Cargo.toml" | "Cargo.lock" | ""), None) if manifest || path.is_empty() => {}
            _ => return None,
        }
    }
    Some(crates)
}

/// Mutates the Rust code this branch changed, or changed after `since`; fails if the tests miss a mutant.
pub fn mutants(dir: &Path, since: Option<&str>) -> Result<()> {
    let out = log_dir(dir);
    fs::create_dir_all(&out)?;
    let diff = out.join("branch.diff");
    let range = since.map_or_else(|| "main...HEAD".to_owned(), |rev| format!("{rev}..HEAD"));
    let changes = git(dir, &["diff", "--function-context", &range, "--", "*.rs"])?;
    fs::write(&diff, git(dir, &["diff", &range])? + "\n")?;
    let (diff, output) = (diff.to_string_lossy(), out.to_string_lossy());
    // Data tests are ignored tests fed by the environment (ADR 0007); without them their mutants look missed.
    let (data, all) = check::data_env();
    let data: Vec<&str> = data.iter().map(String::as_str).collect();
    // A mutant that hangs a loop waits out the whole timeout: T-0163 spent 82 % of a run on 19 of them at the
    // default 5 times the baseline, one mutant at a time.
    // A mutant of a loop bound can allocate without end: T-0315's exhausted the host's memory three times with
    // tests side by side, so each process gets 6 GB of address space and the tests of one mutant run in turn.
    let capped = ["NEXTEST_TEST_THREADS=1", "RUST_TEST_THREADS=1", "prlimit", "--as=6144000000"];
    let mutants = [
        "cargo",
        "mutants",
        "--no-shuffle",
        "--jobs",
        "2",
        "--jobserver-tasks",
        "8",
        "--timeout-multiplier",
        "6",
    ];
    let mutants = [&capped[..], &mutants, &["--in-diff", &diff, "--output", &output]].concat();
    // The first failure kills the tests still running: waiting for a slow one turned caught mutants into timeouts.
    let ignored: &[&str] = if all {
        &["--test-tool", "nextest", "--", "--run-ignored", "all", "--max-fail=1:immediate"]
    } else {
        &[]
    };
    let gui = interface(&changes)?;
    check::step(dir, "mutants", &[&["env"], &data[..], &mutants, gui, ignored].concat())?;
    // The counts are the evidence a worker reports: `N mutants tested: ... caught, ... unviable`.
    let log = fs::read_to_string(out.join("mutants.log"))?;
    println!("{}", log.lines().last().unwrap_or_default());
    // A clean run once hid that no test needed a slack in a validating constructor (T-0270).
    for file in constructors(&changes) {
        println!(
            "not mutated: `fn new` in {file}. cargo-mutants skips every function of that name: \
             perturb each check in it by hand and report which test fails."
        );
    }
    Ok(())
}

/// The feature a mutants run needs when `diff` changes the viewer's interface, which is off by default
/// (ADR 0058 item 3). cargo-mutants tests each mutant with its own crate alone and cargo refuses the feature
/// without the viewer, so such a branch may change no other crate's code; its tests have nothing to mutate.
fn interface(diff: &str) -> Result<&'static [&'static str]> {
    let mut files = diff.lines().filter_map(|l| l.strip_prefix("+++ b/"));
    if !files.clone().any(|f| f.starts_with("apps/apsis-viewer/src/gui/")) {
        return Ok(&[]);
    }
    ensure!(
        files.all(|f| f.starts_with("apps/apsis-viewer/") || f.contains("/tests/")),
        "FAIL mutants: the branch changes the viewer's interface and another crate's code. \
         A task does one or the other: ask the lead to split it."
    );
    Ok(&check::GUI)
}

/// The files of `diff`, taken with whole functions, that add or change a function named `new`, once each.
fn constructors(diff: &str) -> Vec<&str> {
    let (mut file, mut inside, mut found) = ("", false, vec![]);
    for line in diff.lines() {
        if let Some(path) = line.strip_prefix("+++ b/") {
            (file, inside) = (path, false);
        } else if line.contains("fn ") {
            inside = line.contains("fn new(") || line.contains("fn new<");
        }
        if inside && line.starts_with('+') && !found.contains(&file) {
            found.push(file);
        }
    }
    found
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
        // The worktree's own xtask, not this one: the dataset manifest is compiled in, so a task that
        // pins a dataset has data tests this binary cannot feed (T-0213).
        // The gate runs once, on the top of the stack, which holds every commit below it.
        let gate: &[&str] = if Some(id) == stack.last() { &["--full"] } else { &["--no-gate"] };
        let own = Command::new("cargo")
            .args(["xtask", "verify"])
            .args(gate)
            .current_dir(&worktree)
            .status()?;
        ensure!(own.success(), "FAIL verify of {branch}");
        worktrees.push(worktree);
        base = branch;
    }
    git(root, &["merge", "--ff-only", &base])?;

    let mut closed = vec![];
    for (id, worktree) in stack.iter().zip(&worktrees) {
        let worktree = worktree.to_str().context("worktree path is not UTF-8")?;
        let _ = git(root, &["worktree", "unlock", worktree]);
        git(root, &["worktree", "remove", worktree])?;
        git(root, &["branch", "-d", &format!("task/{id}")])?;
        for path in [format!("tasks/{id}.toml"), format!("tasks/{id}.stub")] {
            if root.join(&path).exists() {
                git(root, &["rm", "-r", "--quiet", &path])?;
                closed.push(path);
            }
        }
    }
    // Claude Code leaves one `worktree-agent-*` branch per subagent worktree.
    for stale in git(root, &["branch", "--merged", "main", "--list", "worktree-agent-*"])?.lines() {
        git(root, &["branch", "-d", stale.trim()])?;
    }
    let ids = stack.join(" and ");
    // Only the closed contracts: whatever else the lead staged meanwhile keeps its own commit (T-0230).
    let message = format!("chore(tasks): close {ids}");
    let mut commit = vec!["commit", "--quiet", "-m", &message, "--"];
    commit.extend(closed.iter().map(String::as_str));
    git(root, &commit)?;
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

#[cfg(test)]
mod tests {
    use super::{affected, check, interface, lost};
    use std::path::Path;

    #[test]
    fn affected_names_each_crate_once_and_gives_up_outside_them() {
        let changed = "crates/a/src/x.rs\napps/b/tests/y.rs\ncrates/a/Cargo.toml\ndocs/plan.md\ntasks/T-1.toml";
        assert_eq!(affected(changed, false), Some(vec!["a".to_owned(), "b".to_owned()]));
        assert_eq!(affected("docs/adr/1.md", false), Some(vec![]));
        assert_eq!(affected("crates/a/src/x.rs\nscenarios/leo.toml", false), None);
        assert_eq!(affected("Cargo.toml", false), None);
        assert_eq!(affected("apps/b/src/x.rs\n\nCargo.lock", false), None);
        let grown = "Cargo.toml\nCargo.lock\n\napps/b/src/x.rs";
        assert_eq!(affected(grown, true), Some(vec!["b".to_owned()]));
        assert_eq!(affected("Cargo.toml\nxtask/src/main.rs", true), None);
    }

    #[test]
    fn a_literal_path_in_a_missing_directory_is_lost_and_a_new_directory_owned_whole_is_not() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().expect("the workspace");
        let owns = [
            "crates/apsis-cli/{src/lib.rs,tests/{a,b}.rs}",
            "crates/apsis-absent/src/lib.rs",
            "apps/apsis-cli/{src/lib.rs,tests/{a,b}.rs}",
            "crates/apsis-absent/**",
            "crates/apsis-io/tests/data/absent/*",
            "crates/apsis-net/tests/absent.rs",
            "apps/apsis-viewer/**",
            "Cargo.toml",
        ]
        .map(str::to_owned);
        assert_eq!(lost(root, &owns), [&owns[0], &owns[1]]);
    }

    #[test]
    fn interface_is_on_for_a_changed_gui_file_and_refuses_another_crates_code() {
        let gui = "+++ b/apps/apsis-viewer/src/gui/mod.rs\n+x\n";
        assert_eq!(interface(gui).unwrap(), check::GUI);
        let tests =
            format!("{gui}+++ b/apps/apsis-viewer/src/view.rs\n+++ b/crates/a/tests/t.rs\n");
        assert_eq!(interface(&tests).unwrap(), check::GUI);
        assert!(interface(&format!("{gui}+++ b/crates/a/src/x.rs\n")).is_err());
        assert!(interface(&format!("+++ b/apps/apsis-cli/src/lib.rs\n{gui}")).is_err());
        let named = "+++ b/xtask/src/task.rs\n+ \"apps/apsis-viewer/src/gui/\"\n";
        assert_eq!(interface(named).unwrap(), [""; 0]);
    }

    #[test]
    fn constructors_names_each_file_that_changes_a_new() {
        let diff = "+++ b/a.rs\n impl A {\n pub fn new(\n+  x: f64,\n fn old() {\n\
                    +++ b/b.rs\n fn new() {\n fn other() {\n+ 1\n+++ b/c.rs\n+fn new<T>() {\n+}";
        assert_eq!(super::constructors(diff), ["a.rs", "c.rs"]);
    }
}
