//! A twin session (ADR 0040, 0046): a std twin thread owns the scenario and its [`Twin`]; a predictor thread
//! scoped on it drains one fork at a time. Inputs arrive on a bounded channel and are recorded, with the digest
//! of the plan they made, before anything is published; the latest estimate and prediction go out on `watch`.

use apsis_io::scenario::Scenario;
use apsis_io::session::Recorder;
use apsis_sim::branch::{Branch, Provenance};
use apsis_sim::run::{Plan, RunError, StateEvent};
use apsis_sim::snapshot::{SnapshotError, digest};
use apsis_sim::twin::{Input, Twin};
use apsis_sim::world::WorldState;
use std::fs::File;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use tokio::sync::{mpsc, oneshot, watch};

/// Inputs the channel holds before a sender waits for room.
pub const CAPACITY: usize = 1024;

/// Where the twin answers an input: the digest of the new plan, or why it was refused.
pub type Reply = oneshot::Sender<Result<[u8; 32], RunError>>;

/// One fork of a plan, drained: samples and state events from the fork on.
pub struct Prediction {
    /// Where the fork came from.
    pub provenance: Provenance,
    /// The world at each sample.
    pub samples: Vec<WorldState>,
    /// The state events, in order.
    pub events: Vec<StateEvent>,
    /// How the run ended; never [`RunError::Cancelled`], such a prediction is not published.
    pub stop: Result<(), RunError>,
}

/// The handles to a running session.
pub struct Session {
    /// Inputs in arrival order, each with the reply it wants; the session ends when every sender is dropped.
    pub inputs: mpsc::Sender<(Input, Option<Reply>)>,
    /// The latest accepted plan and its digest.
    pub estimate: watch::Receiver<Arc<(Plan, [u8; 32])>>,
    /// The latest finished prediction, `None` before the first.
    pub prediction: watch::Receiver<Option<Arc<Prediction>>>,
    /// The twin thread: `Ok` once the inputs end, else the record error.
    pub thread: JoinHandle<Result<(), SnapshotError>>,
}

/// The newest fork not yet taken, and whether the twin is done.
struct Mail<'a> {
    fork: Option<Branch<'a>>,
    closed: bool,
}

type Mailbox<'a> = (Mutex<Mail<'a>>, Condvar);

fn locked<'m, 'a>(mail: &'m Mailbox<'a>) -> MutexGuard<'m, Mail<'a>> {
    mail.0.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Closes the mailbox when dropped, so the predictor ends even if the twin panics.
struct Close<'m, 'a>(&'m Mailbox<'a>);

impl Drop for Close<'_, '_> {
    fn drop(&mut self) {
        locked(self.0).closed = true;
        self.0.1.notify_all();
    }
}

/// Starts a session on `scenario`, recording to `record`.
///
/// # Panics
/// If the scenario's plan does not serialise.
#[must_use]
pub fn spawn(scenario: Scenario, record: File) -> Session {
    let (inputs, taken) = mpsc::channel(CAPACITY);
    let first = digest(&scenario.plan, &scenario.physics).expect("a plan serialises");
    let (estimate_out, estimate) = watch::channel(Arc::new((scenario.plan.clone(), first)));
    let (prediction_out, prediction) = watch::channel(None);
    let thread = thread::spawn(move || {
        let mail = (Mutex::new(Mail { fork: None, closed: false }), Condvar::new());
        let cancel = AtomicBool::new(false);
        thread::scope(|scope| {
            scope.spawn(|| predict(&mail, &cancel, &prediction_out));
            let _close = Close(&mail);
            serve(&scenario, record, taken, (&mail, &cancel), &estimate_out)
        })
    });
    Session { inputs, estimate, prediction, thread }
}

fn serve<'a>(
    s: &'a Scenario,
    record: File,
    mut taken: mpsc::Receiver<(Input, Option<Reply>)>,
    (mail, cancel): (&Mailbox<'a>, &AtomicBool),
    estimate: &watch::Sender<Arc<(Plan, [u8; 32])>>,
) -> Result<(), SnapshotError> {
    let mut record = Recorder::new(record, &s.plan, &s.physics)?;
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
    // Under the lock, so the predictor never takes a fork and misses the flag that retires its predecessor.
    let post = |twin: &Twin<'a>| {
        if let Ok(fork) = twin.fork() {
            locked(mail).fork = Some(fork);
            cancel.store(true, Relaxed);
            mail.1.notify_one();
        }
    };
    post(&twin);
    while let Some((input, reply)) = taken.blocking_recv() {
        let outcome = match twin.apply(&input) {
            Ok(()) => Ok(digest(twin.plan(), &s.physics)?),
            Err(refused) => Err(refused),
        };
        let accepted = outcome.as_ref().ok().copied();
        record.append(&input, accepted)?;
        if let Some(reply) = reply {
            let _ = reply.send(outcome);
        }
        if let Some(plan) = accepted {
            estimate.send_replace(Arc::new((twin.plan().clone(), plan)));
            post(&twin);
        }
    }
    Ok(())
}

/// Drains the newest fork until the mailbox is closed and empty, publishing each unless it was cancelled.
fn predict(mail: &Mailbox, cancel: &AtomicBool, out: &watch::Sender<Option<Arc<Prediction>>>) {
    loop {
        let branch = {
            let waited = mail.1.wait_while(locked(mail), |m| m.fork.is_none() && !m.closed);
            let mut m = waited.unwrap_or_else(PoisonError::into_inner);
            let Some(branch) = m.fork.take() else { return };
            cancel.store(false, Relaxed);
            branch
        };
        let (provenance, mut samples, mut events) = (branch.provenance(), vec![], vec![]);
        let stop = (|| {
            let mut run = branch.start()?;
            run.cancel_on(cancel);
            while let Some(world) = run.next_sample()? {
                samples.push(world.clone());
                events.extend_from_slice(run.events());
            }
            Ok(())
        })();
        if !matches!(stop, Err(RunError::Cancelled)) {
            out.send_replace(Some(Arc::new(Prediction { provenance, samples, events, stop })));
        }
    }
}
