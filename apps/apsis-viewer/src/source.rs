//! What the viewer shows and where it comes from (ADR 0057).

use apsis_core::ephemeris::Ephemeris;
use apsis_io::record::{self, Output, RecordError};
use apsis_io::scenario::{Physics, Scenario};
use apsis_net::session::{self, Prediction, Reply, Session};
use apsis_sim::branch::{Origin, Provenance};
use apsis_sim::run::{Plan, RunError};
use apsis_sim::{snapshot::SnapshotError, snapshot::digest, twin::Input, world::WorldState};
use std::{fs::File, io, path::Path, sync::Arc};
use tokio::sync::{mpsc::error::TrySendError, oneshot};

/// What a scenario holds that the session does not publish.
pub struct Scene {
    /// Forces, detectors, constraints and their names.
    pub physics: Physics,
    /// Gravitational parameter of the central body, m^3/s^2; `None` for a centre without one.
    pub mu: Option<f64>,
    /// The scenario's ephemeris from [`files`]; `None` from [`Live::open`], which does not pass it on.
    pub ephemeris: Option<Arc<Ephemeris>>,
}

/// What a frame draws.
pub struct Shown {
    /// The latest accepted plan and its digest.
    pub plan: Arc<(Plan, [u8; 32])>,
    /// The latest prediction taken; `None` before the first.
    pub prediction: Option<Arc<Prediction>>,
    /// The plan `prediction` was computed from.
    pub predicted: Option<Arc<(Plan, [u8; 32])>>,
    /// Samples before the start of `predicted`, as earlier predictions had them: not the truth.
    pub past: Vec<WorldState>,
    /// Whether `prediction` is of an older plan than `plan`.
    pub stale: bool,
}

/// Reads what `apsis run --out` wrote for the whole of `scenario`, without `--hours`. The samples start after
/// the plan's start, as a session's do. The files hold no covariance.
///
/// Of the prediction, the files do not give: `provenance`, set to the unchanged plan from before its first
/// sample; `stop`, `Ok` as of a finished run; `last`, `None` as an end off the output grid is the last sample;
/// and `least`, empty, as the margins file has no reader.
///
/// # Panics
/// If a plan does not serialise.
pub fn files(scenario: Scenario, out: &Output) -> Result<(Scene, Shown), RecordError> {
    // A file of another length than the first track is of a run that did not finish writing.
    let whole = |path: &Path, found: usize, want: usize| {
        let short = || io::Error::from(io::ErrorKind::UnexpectedEof).into();
        (found == want)
            .then_some(())
            .ok_or_else(|| RecordError::File { path: path.into(), source: short() })
    };
    let mut tracks = Vec::<Vec<_>>::new();
    for c in scenario.plan.world.config().iter() {
        let path = record::track_path(out, &c.name);
        let mut track = record::read_track(out, &path)?;
        whole(&path, track.len(), tracks.first().map_or(track.len(), Vec::len))?;
        if c.subsystems.is_some() {
            let path = record::subsystems_path(out, &c.name);
            let levels = record::read_subsystems(&path)?;
            whole(&path, levels.len(), track.len())?;
            track.iter_mut().zip(levels).for_each(|(state, z)| state.subsystems = Some(z));
        }
        tracks.push(track);
    }
    // The first row is the plan's start.
    let samples = (1..tracks[0].len())
        .map(|k| WorldState { spacecraft: tracks.iter().map(|t| t[k]).collect() })
        .collect();
    let events = record::read_events(&scenario, &record::events_path(out))?;
    let violations = if scenario.constraints.is_empty() {
        vec![]
    } else {
        record::read_violations(&scenario, &record::constraint_paths(out)[0])?
    };
    let changes = if record::has_subsystems(&scenario) {
        record::read_changes(&scenario, &record::changes_path(out))?
    } else {
        vec![]
    };
    let published = digest(&scenario.plan, &scenario.physics).expect("a plan serialises");
    let origin =
        Origin { plan: digest(&scenario.plan, &()).expect("a plan serialises"), fork: None };
    let prediction = Prediction {
        provenance: Provenance { origin, until: None },
        samples,
        events,
        violations,
        least: vec![],
        stop: Ok(()),
        changes,
        last: None,
    };
    let plan = Arc::new((scenario.plan, published));
    let shown = Shown {
        plan: plan.clone(),
        prediction: Some(Arc::new(prediction)),
        predicted: Some(plan),
        past: vec![],
        stale: false,
    };
    let Scenario { physics, mu, ephemeris, .. } = scenario;
    Ok((Scene { physics, mu, ephemeris }, shown))
}

/// A session live in this process.
pub struct Live {
    session: Session,
    /// As of the last [`Live::poll`].
    pub shown: Shown,
}

impl Live {
    /// Starts a session on `scenario`, recording to `record`.
    ///
    /// # Panics
    /// If a plan does not serialise.
    #[must_use]
    pub fn open(scenario: Scenario, record: File) -> (Scene, Self) {
        let scene = Scene { physics: scenario.physics.clone(), mu: scenario.mu, ephemeris: None };
        let session = session::spawn(scenario, record);
        let plan = session.estimate.borrow().clone();
        let shown = Shown { plan, prediction: None, predicted: None, past: vec![], stale: false };
        (scene, Self { session, shown })
    }

    /// Takes what the session has published; call once a frame. A prediction of an older plan than the latest
    /// is not taken.
    ///
    /// # Panics
    /// If a plan does not serialise.
    pub fn poll(&mut self) {
        // The prediction first: its plan was published before it, so the plan read next is never older.
        // Each borrow ends with its statement: a held `Ref` blocks the twin.
        let prediction = self.session.prediction.borrow().clone();
        let shown = &mut self.shown;
        shown.plan = self.session.estimate.borrow().clone();
        // `Origin` digests the plan alone, not the published digest of plan and physics.
        let plan = digest(&shown.plan.0, &()).expect("a plan serialises");
        if let Some(new) = prediction.filter(|p| p.provenance.origin.plan == plan) {
            if let Some(old) = &shown.prediction {
                let start = shown.plan.0.world.state().spacecraft[0].orbit.epoch;
                let before = |w: &&WorldState| w.spacecraft[0].orbit.epoch < start;
                shown.past.extend(old.samples.iter().take_while(before).cloned());
            }
            shown.prediction = Some(new);
            shown.predicted = Some(shown.plan.clone());
        }
        shown.stale = shown.prediction.as_ref().is_some_and(|p| p.provenance.origin.plan != plan);
    }

    /// Sends `input` without blocking; the receiver gets the new plan's digest, or why the input was refused.
    #[expect(clippy::result_large_err, clippy::type_complexity, reason = "ADR 0057's signature")]
    pub fn submit(
        &self,
        input: Input,
    ) -> Result<oneshot::Receiver<Result<[u8; 32], RunError>>, TrySendError<(Input, Option<Reply>)>>
    {
        let (reply, answer) = oneshot::channel();
        self.session.inputs.try_send((input, Some(reply))).map(|()| answer)
    }

    /// Ends the inputs and waits for the twin.
    ///
    /// # Panics
    /// If the twin thread panicked.
    pub fn close(self) -> Result<(), SnapshotError> {
        let Session { inputs, thread, .. } = self.session;
        drop(inputs);
        thread.join().expect("the twin thread does not panic")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_io::scenario::{Format, parse};
    use std::time::{Duration, Instant};
    use tokio::sync::watch;

    /// Polls until the latest plan's prediction is shown; the bound only stops a hang.
    fn predicted(live: &mut Live) -> Arc<Prediction> {
        let deadline = Instant::now() + Duration::from_secs(15);
        loop {
            live.poll();
            if let Some(prediction) = live.shown.prediction.clone().filter(|_| !live.shown.stale) {
                return prediction;
            }
            assert!(Instant::now() < deadline, "no prediction");
            std::thread::yield_now();
        }
    }

    #[test]
    fn an_old_prediction_is_stale_until_the_new_one_is_taken() {
        let text = include_str!("../../../scenarios/leo-24h.toml");
        let null = File::create("/dev/null").expect("opens");
        let mut live = Live::open(parse(text, Format::Toml).expect("valid"), null).1;
        let (old, first) = (predicted(&mut live), live.shown.plan.1);
        // Holds `poll` at the old prediction, however soon the predictor publishes the new one.
        let (_, held) = watch::channel(Some(old.clone()));
        let real = std::mem::replace(&mut live.session.prediction, held);
        let input = Input::Cancel(live.shown.plan.0.schedule.events()[0]);
        live.submit(input).expect("room").blocking_recv().expect("answered").expect("accepted");
        live.poll();
        assert!(live.shown.stale);
        assert_eq!(live.shown.prediction.as_ref().map(|p| p.provenance), Some(old.provenance));
        assert_eq!(live.shown.predicted.as_ref().map(|p| p.1), Some(first));
        live.session.prediction = real;
        let new = predicted(&mut live).provenance.origin.plan;
        assert_eq!(Ok(new), digest(&live.shown.plan.0, &()));
        assert_eq!(live.shown.predicted.as_ref().map(|p| p.1), Some(live.shown.plan.1));
        live.close().expect("recorded");
    }
}
