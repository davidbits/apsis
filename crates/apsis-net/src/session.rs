//! A twin session (ADR 0040): a std twin thread owns the scenario and its [`Twin`], a predictor thread scoped on it
//! drains one fork at a time; each input is recorded with its plan's digest before anything is published.

use apsis_io::{scenario::Scenario, session::Recorder};
use apsis_sim::branch::{Branch, Provenance};
use apsis_sim::run::{Plan, RunError, StateEvent};
use apsis_sim::snapshot::{SnapshotError, digest};
use apsis_sim::{
    twin::{Input, Twin},
    world::WorldState,
};
use std::fs::File;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::mpsc::channel;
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

/// Starts a session on `scenario`, recording to `record`.
///
/// # Panics
/// If a plan does not serialise.
#[must_use]
pub fn spawn(scenario: Scenario, record: File) -> Session {
    let (inputs, mut taken) = mpsc::channel::<(Input, Option<Reply>)>(CAPACITY);
    let first = digest(&scenario.plan, &scenario.physics).expect("a plan serialises");
    let (estimate_out, estimate) = watch::channel(Arc::new((scenario.plan.clone(), first)));
    let (prediction_out, prediction) = watch::channel(None);
    let thread = thread::spawn(move || {
        let (forks, drained) = channel::<(Branch, Arc<AtomicBool>)>();
        let s = &scenario;
        thread::scope(move |scope| {
            scope.spawn(move || {
                for (branch, cancel) in drained {
                    let (provenance, mut samples, mut events) =
                        (branch.provenance(), vec![], vec![]);
                    let stop = (|| {
                        let mut run = branch.start()?;
                        run.cancel_on(&cancel);
                        while let Some(world) = run.next_sample()? {
                            samples.push(world.clone());
                            events.extend_from_slice(run.events());
                        }
                        Ok(())
                    })();
                    if !matches!(stop, Err(RunError::Cancelled)) {
                        let published = Prediction { provenance, samples, events, stop };
                        prediction_out.send_replace(Some(Arc::new(published)));
                    }
                }
            });
            let mut record = Recorder::new(record, &s.plan, &s.physics)?;
            let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
            let mut running = Arc::<AtomicBool>::default();
            while let Some((input, reply)) = taken.blocking_recv() {
                let outcome = twin
                    .apply(&input)
                    .map(|()| digest(twin.plan(), &s.physics).expect("a plan serialises"));
                let accepted = outcome.as_ref().ok().copied();
                record.append(&input, accepted)?;
                if let Some(reply) = reply {
                    let _ = reply.send(outcome);
                }
                if let Some(plan) = accepted {
                    estimate_out.send_replace(Arc::new((twin.plan().clone(), plan)));
                    if let Ok(fork) = twin.fork() {
                        running.store(true, Relaxed);
                        running = Arc::default();
                        let _ = forks.send((fork, running.clone()));
                    }
                }
            }
            Ok(())
        })
    });
    Session { inputs, estimate, prediction, thread }
}
