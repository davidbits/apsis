//! Crate layering: a crate may depend only on workspace crates in lower layers.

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
    }
    Ok(())
}
