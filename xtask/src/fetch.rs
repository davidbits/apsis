//! `cargo xtask fetch`: downloads the pinned datasets into the shared cache (ADR 0007).

use std::fs::{self, File};
use std::io;
use std::sync::Arc;

use anyhow::{Context, Result, bail};
use apsis_io::dataset::manifest;
use ureq::Agent;
use ureq::tls::{Certificate, TlsConfig};

/// Downloads every dataset that is absent or fails verification; a verified cache needs no network.
pub fn run() -> Result<()> {
    let mut agent = None;
    for (name, dataset) in manifest() {
        let path = dataset.path();
        if path.exists() && dataset.verify(&path).is_ok() {
            println!("ok   {name}");
            continue;
        }
        let part = path.with_added_extension("part");
        fs::create_dir_all(path.parent().context("cache path has no parent")?)?;
        let response = agent
            .get_or_insert_with(agent_with_os_roots)
            .get(&dataset.url)
            .call()
            .with_context(|| format!("FAIL fetch {name} from {}", dataset.url))?;
        io::copy(&mut response.into_body().into_reader(), &mut File::create(&part)?)?;
        if let Err(e) = dataset.verify(&part) {
            fs::remove_file(&part)?;
            bail!(
                "FAIL fetch {name} from {}: {e}; re-pinning is a reviewed manifest edit",
                dataset.url
            );
        }
        fs::rename(&part, &path)?;
        println!("ok   {name} (downloaded)");
    }
    Ok(())
}

/// TLS through `ring` and the OS trust store: `webpki-roots` is outside the allowed licences.
fn agent_with_os_roots() -> Agent {
    #[expect(deprecated, reason = "ADR 0007 picks ring: aws-lc-rs needs a C toolchain in the gate")]
    let provider = rustls::crypto::ring::default_provider();
    let roots = rustls_native_certs::load_native_certs().certs;
    let tls = TlsConfig::builder()
        .root_certs(roots.iter().map(|c| Certificate::from_der(c).to_owned()).into())
        .unversioned_rustls_crypto_provider(Arc::new(provider))
        .build();
    Agent::config_builder().tls_config(tls).build().new_agent()
}
