//! Turns what the user does into `Input`s for the session (ADR 0057).

use crate::source::Live;
use apsis_sim::{run::RunError, schedule::Event, twin::Input};
use hifitime::{Duration, Epoch};
use tokio::sync::{mpsc::error::TrySendError, oneshot, oneshot::error::TryRecvError};

/// What the user does to the mission.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    /// Schedules an event.
    Add(Event),
    /// Cancels a scheduled event.
    Delete(Event),
    /// Schedules `new` and, once it is accepted, cancels `old`.
    #[expect(missing_docs, reason = "the variant's doc names both")]
    Edit { old: Event, new: Event },
}

/// How far a command has got.
#[derive(Debug, PartialEq)]
pub enum State {
    /// An input is with the session, unanswered.
    Waiting,
    /// Accepted: the digest of the resulting plan and its physics.
    Done([u8; 32]),
    /// The engine refused an input.
    Refused(RunError),
    /// The channel was full; [`Submitted::step`] tries again.
    NotSent,
    /// The session ended without answering.
    Closed,
}

/// A command on its way through the session.
pub struct Submitted {
    command: Command,
    input: Input,
    /// Sent once `input` is accepted.
    then: Option<Input>,
    reply: Option<oneshot::Receiver<Result<[u8; 32], RunError>>>,
    state: State,
}

impl Command {
    /// Sends the command's first input without blocking.
    #[must_use]
    pub fn submit(self, live: &Live) -> Submitted {
        let (input, then) = match self {
            Self::Add(event) => (Input::Schedule(event), None),
            Self::Delete(event) => (Input::Cancel(event), None),
            Self::Edit { old, new } => (Input::Schedule(new), Some(Input::Cancel(old))),
        };
        let state = State::NotSent;
        let mut submitted = Submitted { command: self, input, then, reply: None, state };
        submitted.step(live);
        submitted
    }
}

impl Submitted {
    /// Takes the reply or retries the send, without blocking; call once a frame.
    pub fn step(&mut self, live: &Live) -> &State {
        match (&self.state, &mut self.reply) {
            (State::NotSent, _) => self.send(live),
            (State::Waiting, Some(reply)) => match reply.try_recv() {
                Ok(Ok(plan)) => match self.then.take() {
                    Some(next) => {
                        self.input = next;
                        self.send(live);
                    }
                    None => self.state = State::Done(plan),
                },
                Ok(Err(error)) => self.state = State::Refused(error),
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Closed) => self.state = State::Closed,
            },
            _ => {}
        }
        &self.state
    }

    /// What was submitted.
    #[must_use]
    pub fn command(&self) -> &Command {
        &self.command
    }

    fn send(&mut self, live: &Live) {
        self.state = match live.submit(self.input).map(|reply| self.reply = Some(reply)) {
            Ok(()) => State::Waiting,
            Err(TrySendError::Full(_)) => State::NotSent,
            Err(TrySendError::Closed(_)) => State::Closed,
        };
    }
}

/// `at` to the whole second, half away from zero on the seconds since the reference of its time scale.
#[must_use]
pub fn pick(at: Epoch) -> Epoch {
    const SECOND: i128 = 1_000_000_000; // ns
    // `Epoch::round` is wrong before the reference.
    let ns = at.duration.total_nanoseconds();
    let whole = (ns + ns.signum() * SECOND / 2) / SECOND * SECOND;
    Epoch::from_duration(Duration::from_total_nanoseconds(whole), at.time_scale)
}
