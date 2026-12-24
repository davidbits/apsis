//! Commands on a live session on `leo-24h`, headless.

use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::{branch::BranchError, run::RunError, world::SpacecraftId};
use apsis_viewer::command::{Command, State, Submitted, pick};
use apsis_viewer::source::Live;
use hifitime::{Epoch, TimeScale, Unit};
use std::{fs::File, io, os::fd::OwnedFd, thread, time::Duration, time::Instant};

fn scenario() -> Scenario {
    parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid")
}

fn open() -> Live {
    Live::open(scenario(), File::create("/dev/null").expect("opens")).1
}

fn events(live: &Live) -> &[Event] {
    live.shown.plan.0.schedule.events()
}

/// An inertial impulse of 1 m/s along x, `after` seconds past the plan's start.
fn maneuver(live: &Live, after: i64) -> Event {
    let epoch = live.shown.plan.0.world.state().spacecraft[0].orbit.epoch + after * Unit::Second;
    let delta_v = [1.0, 0.0, 0.0].into();
    Event::Maneuver(SpacecraftId(0), ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial })
}

/// The bound only stops a hang.
fn until(mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(15);
    while !done() {
        assert!(Instant::now() < deadline, "no answer");
        thread::yield_now();
    }
}

/// Steps until the command is over, then takes the plan.
fn settle<'a>(submitted: &'a mut Submitted, live: &mut Live) -> &'a State {
    until(|| !matches!(submitted.step(live), State::Waiting | State::NotSent));
    live.poll();
    submitted.step(live)
}

#[test]
fn an_added_maneuver_is_in_the_plan_whose_digest_done_carries() {
    let mut live = open();
    let added = maneuver(&live, 5000);
    let mut submitted = Command::Add(added).submit(&live);
    assert_eq!(settle(&mut submitted, &mut live), &State::Done(live.shown.plan.1));
    assert!(events(&live).contains(&added));
}

#[test]
fn a_deleted_maneuver_is_gone() {
    let mut live = open();
    let mut submitted = Command::Delete(events(&live)[0]).submit(&live);
    assert_eq!(settle(&mut submitted, &mut live), &State::Done(live.shown.plan.1));
    assert_eq!(events(&live), []);
}

#[test]
fn an_edit_schedules_the_new_event_before_it_cancels_the_old() {
    let mut live = open();
    let (old, new) = (events(&live)[0], maneuver(&live, 5000));
    let mut submitted = Command::Edit { old, new }.submit(&live);
    // Without a step only the first input is sent.
    until(|| {
        live.poll();
        events(&live).contains(&new)
    });
    assert!(events(&live).contains(&old));
    assert_eq!(settle(&mut submitted, &mut live), &State::Done(live.shown.plan.1));
    assert_eq!(events(&live), [new]);
}

#[test]
fn a_refused_edit_keeps_the_old_event() {
    let mut live = open();
    let (old, new) = (events(&live)[0], maneuver(&live, -1));
    let mut submitted = Command::Edit { old, new }.submit(&live);
    let state = settle(&mut submitted, &mut live);
    assert_eq!(state, &State::Refused(RunError::Branch(BranchError::Outside)));
    assert_eq!(events(&live), [old]);
}

#[test]
fn a_refused_cancel_ends_the_edit_with_its_new_event_scheduled() {
    let mut live = open();
    let (old, new) = (maneuver(&live, 6000), maneuver(&live, 5000));
    let mut submitted = Command::Edit { old, new }.submit(&live);
    let state = settle(&mut submitted, &mut live);
    assert_eq!(state, &State::Refused(RunError::Branch(BranchError::NoSuchEvent)));
    assert!(events(&live).contains(&new));
}

#[test]
fn a_command_to_an_ended_session_is_closed() {
    let full = File::options().write(true).open("/dev/full").expect("opens");
    let mut live = Live::open(scenario(), full).1;
    let add = Command::Add(maneuver(&live, 5000));
    assert_eq!(settle(&mut add.submit(&live), &mut live), &State::Closed);
    // The channel is closed by now, so this one cannot be sent.
    assert_eq!(add.submit(&live).step(&live), &State::Closed);
}

#[test]
fn a_full_channel_keeps_the_command_until_a_later_step_sends_it() {
    let mut scenario = scenario();
    // The record's header is then far over a pipe's 64 KiB: the twin takes no input until it is read.
    scenario.plan.schedule = Schedule::new(vec![scenario.plan.schedule.events()[0]; 5000]);
    let (mut unread, record) = io::pipe().expect("a pipe");
    let mut live = Live::open(scenario, File::from(OwnedFd::from(record))).1;
    let added = maneuver(&live, 5000);
    while live.submit(apsis_sim::twin::Input::Cancel(added)).is_ok() {} // refused: not scheduled
    let mut submitted = Command::Add(added).submit(&live);
    assert_eq!(submitted.step(&live), &State::NotSent);
    assert_eq!(submitted.command(), &Command::Add(added));
    thread::spawn(move || io::copy(&mut unread, &mut io::sink()));
    assert_eq!(settle(&mut submitted, &mut live), &State::Done(live.shown.plan.1));
    assert!(events(&live).contains(&added));
}

#[test]
fn a_picked_epoch_is_on_the_second() {
    let epoch = |ms: i64| Epoch::from_duration(ms * Unit::Millisecond, TimeScale::TDB);
    // Milliseconds since the reference: picked, expected.
    let halves = [(7_499, 7_000), (7_500, 8_000), (-7_499, -7_000), (-7_500, -8_000)];
    for (at, whole) in halves.into_iter().chain([(7_000, 7_000), (-7_000, -7_000)]) {
        let picked = pick(epoch(at));
        assert_eq!((picked, picked.time_scale), (epoch(whole), TimeScale::TDB), "{at}");
    }
}
