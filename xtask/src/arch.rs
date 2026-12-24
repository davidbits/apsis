//! Crate layering: a crate may depend only on workspace crates in lower layers. And the viewer's test programs:
//! one that uses the interface declares the feature, or it breaks every gate that builds the viewer without it.

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use anyhow::{Context, Result, bail};
use cargo_metadata::MetadataCommand;
use serde::Deserialize;

#[derive(Deserialize)]
struct Layers {
    layers: Vec<Vec<String>>,
}

/// What only the feature `gui` of the viewer provides (ADR 0058 item 3).
const INTERFACE: [&str; 3] = ["apsis_viewer::gui", "eframe", "egui_kittest"];

pub fn check(root: &Path) -> Result<()> {
    let Layers { layers } = toml::from_str(&fs::read_to_string(root.join("layers.toml"))?)?;
    let rank: HashMap<&str, usize> = layers
        .iter()
        .enumerate()
        .flat_map(|(i, layer)| layer.iter().map(move |c| (c.as_str(), i)))
        .collect();
    let meta = MetadataCommand::new().current_dir(root).no_deps().exec()?;
    for pkg in meta.workspace_packages().into_iter().filter(|p| p.name != "xtask") {
        let layer = rank.get(pkg.name.as_str()).with_context(|| {
            format!(
                "FAIL arch: `{}` is not in layers.toml. The lead places every crate in a layer.",
                pkg.name
            )
        })?;
        if let Some(dep) =
            pkg.dependencies.iter().find(|d| rank.get(d.name.as_str()).is_some_and(|r| r >= layer))
        {
            bail!(
                "FAIL arch: `{}` may not depend on `{}`: only lower layers of layers.toml are allowed. \
                 Move the shared code down a layer, or define a trait in the lower crate.",
                pkg.name,
                dep.name
            );
        }
        for test in pkg.targets.iter().filter(|t| t.is_test() && t.required_features.is_empty()) {
            let source = fs::read_to_string(&test.src_path)?;
            if pkg.name == "apsis-viewer" && INTERFACE.iter().any(|name| source.contains(name)) {
                bail!(
                    "FAIL arch: `{}` uses the viewer's interface without its feature, so it does not compile \
                     in a gate that builds the viewer as a dependent. In apps/apsis-viewer/Cargo.toml add \
                     `[[test]]` with `name = \"{}\"`, `path = \"tests/{}.rs\"` and `required-features = [\"gui\"]`.",
                    test.src_path,
                    test.name,
                    test.name
                );
            }
        }
    }
    Ok(())
}
