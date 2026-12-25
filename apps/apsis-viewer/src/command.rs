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
    Edit {
        /// The scheduled event to replace.
        old: Event,
        /// Its replacement.
        new: Event,
    },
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
        let mut submitted =
            Submitted { command: self, input, then, reply: None, state: State::NotSent };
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
        self.state = match live.submit(self.input.clone()).map(|reply| self.reply = Some(reply)) {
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

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_io::scenario::{Format, Scenario, parse};
    use apsis_sim::schedule::Schedule;
    use std::{fs::File, io, os::fd::OwnedFd, thread, time};

    fn scenario() -> Scenario {
        parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid")
    }

    /// An edit of `old` that has sent its new event and awaits `reply`.
    fn edit(old: Event, reply: oneshot::Receiver<Result<[u8; 32], RunError>>) -> Submitted {
        let command = Command::Edit { old, new: old };
        let (input, then) = (Input::Schedule(old), Some(Input::Cancel(old)));
        Submitted { command, input, then, reply: Some(reply), state: State::Waiting }
    }

    #[test]
    fn a_full_channel_keeps_an_edits_cancel_until_a_later_step_sends_it() {
        let mut scenario = scenario();
        let burn = scenario.plan.schedule.events()[0];
        let Event::Maneuver(id, mut maneuver) = burn else { panic!("a maneuver") };
        maneuver.delta_v *= 2.0;
        let old = Event::Maneuver(id, maneuver);
        maneuver.delta_v *= 2.0;
        let absent = Input::Cancel(Event::Maneuver(id, maneuver));
        // The record's header is then far over a pipe's 64 KiB: the twin takes no input until it is read.
        scenario.plan.schedule = Schedule::new([vec![burn; 5000], vec![old]].concat());
        let (mut unread, record) = io::pipe().expect("a pipe");
        let mut live = Live::open(scenario, File::from(OwnedFd::from(record))).1;
        while live.submit(absent.clone()).is_ok() {}
        let (answer, reply) = oneshot::channel();
        answer.send(Ok([0; 32])).expect("held");
        let mut submitted = edit(old, reply);
        assert_eq!(submitted.step(&live), &State::NotSent);
        thread::spawn(move || io::copy(&mut unread, &mut io::sink()));
        // The bound only stops a hang.
        let deadline = time::Instant::now() + time::Duration::from_secs(15);
        while matches!(submitted.step(&live), State::Waiting | State::NotSent) {
            assert!(time::Instant::now() < deadline, "no answer");
            thread::yield_now();
        }
        assert!(matches!(submitted.state, State::Done(_)), "{:?}", submitted.state);
        live.poll();
        assert!(!live.shown.plan.0.schedule.events().contains(&old));
    }

    #[test]
    fn an_edits_cancel_left_unanswered_is_closed() {
        let live = Live::open(scenario(), File::create("/dev/null").expect("opens")).1;
        let mut submitted = edit(live.shown.plan.0.schedule.events()[0], oneshot::channel().1);
        assert_eq!(submitted.step(&live), &State::Closed);
    }
}
