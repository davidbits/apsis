//! One GET from `CelesTrak` into the content-addressed cache (ADR 0047). Blocking; the only network code.

use apsis_io::catalogue::{CatalogueFileError, Stored, store};
use hifitime::{Epoch, Unit};
use std::{io, path::Path, sync::Arc, time::Duration};
use ureq::{Agent, tls::Certificate, tls::TlsConfig};

/// The `CelesTrak` GP endpoint.
pub const CELESTRAK: &str = "https://celestrak.org/NORAD/elements/gp.php";
/// The usage policy's daily ceiling, bytes; the body limit.
pub const MAX_BYTES: u64 = 100_000_000;

/// A `CelesTrak` group name: non-empty, `[a-z0-9-]+`, so it cannot alter the query.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Group(String);

impl Group {
    /// The group, or `None` if `name` does not match `[a-z0-9-]+`.
    #[must_use]
    pub fn new(name: &str) -> Option<Self> {
        let valid = |c: char| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-';
        (!name.is_empty() && name.chars().all(valid)).then(|| Self(name.to_owned()))
    }
}

/// What to ask for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Query {
    /// One object by NORAD catalogue number.
    Catnr(u32),
    /// A named group, such as `stations`.
    Group(Group),
}

impl Query {
    /// The request URL on `base`, JSON format.
    #[must_use]
    pub fn url(&self, base: &str) -> String {
        match self {
            Self::Catnr(n) => format!("{base}?CATNR={n}&FORMAT=JSON"),
            Self::Group(Group(g)) => format!("{base}?GROUP={g}&FORMAT=JSON"),
        }
    }
}

/// Why a download failed; nothing is written in any case.
#[derive(Debug, thiserror::Error)]
pub enum FetchError {
    /// No network, DNS, TLS, timeout, or a body over [`MAX_BYTES`].
    #[error(transparent)]
    Transport(#[from] ureq::Error),
    /// Any non-200 reply, throttling included.
    #[error("status {status}: {body}")]
    Status {
        /// HTTP status code.
        status: u16,
        /// The first 200 bytes of the reply: `CelesTrak`'s reason.
        body: String,
    },
    /// The reply is not a stored-able GP array.
    #[error(transparent)]
    Store(#[from] CatalogueFileError),
}

/// TLS through `ring` and the OS trust store, as `xtask` (ADR 0007); one try, no redirect.
fn agent() -> Agent {
    #[expect(deprecated, reason = "ADR 0007 picks ring: aws-lc-rs needs a C toolchain in the gate")]
    let provider = rustls::crypto::ring::default_provider();
    let roots = rustls_native_certs::load_native_certs().certs;
    let tls = TlsConfig::builder()
        .root_certs(roots.iter().map(|c| Certificate::from_der(c).to_owned()).into())
        .unversioned_rustls_crypto_provider(Arc::new(provider))
        .build();
    Agent::config_builder()
        .tls_config(tls)
        .http_status_as_error(false)
        .max_redirects(0)
        .max_redirects_will_error(false)
        .timeout_global(Some(Duration::from_secs(60)))
        .build()
        .new_agent()
}

/// Requests `query` from `base` once (no retry) and stores a 200 reply in `dir`.
///
/// Blocking: a caller on the async runtime uses `spawn_blocking`.
pub fn fetch(base: &str, query: &Query, dir: &Path) -> Result<Stored, FetchError> {
    let url = query.url(base);
    let mut reply = agent().get(&url).call()?;
    let status = reply.status().as_u16();
    let body = reply.body_mut().with_config().limit(MAX_BYTES).read_to_vec()?;
    if status != 200 {
        let head = &body[..body.len().min(200)];
        return Err(FetchError::Status {
            status,
            body: String::from_utf8_lossy(head).into_owned(),
        });
    }
    // The cache record keeps whole seconds.
    let retrieved = Epoch::now()
        .map_err(|e| CatalogueFileError::Io(io::Error::other(e)))?
        .round(1 * Unit::Second);
    Ok(store(dir, &body, &url, retrieved)?)
}
