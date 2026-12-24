//! What a run's files tell of its events, against the engine's own run.

mod common;

use apsis_io::scenario::{Format, parse};
use apsis_viewer::events::{Edge, Events, Kind, Lane, When};
use apsis_viewer::palette::Names;
use apsis_viewer::timeline::{Row, Window};
use common::{crowded, equipped, product, recorded, recording};
use hifitime::{Epoch, Unit};
use std::time::{Duration, Instant};

const CONSTRAINTS: &str = include_str!("../../../scenarios/leo-constraints.toml");
const TUMBLE: &str = include_str!("../../../scenarios/leo-tumble.toml");
const POWER: &str = include_str!("../../../scenarios/leo-power.toml");

fn utc(text: &str) -> Epoch {
    apsis_core::time::parse_utc(text).expect("valid")
}

fn lanes(events: &Events, kind: Kind) -> Vec<&Lane> {
    events.lanes.iter().filter(|lane| lane.kind == kind).collect()
}

/// The only event of `kind`.
fn only(events: &Events, kind: Kind) -> &apsis_viewer::events::Event {
    let mut found = events.all.iter().filter(|e| e.kind == kind);
    let first = found.next().expect("one");
    assert_eq!(found.next(), None);
    first
}

#[test]
fn a_violation_is_an_interval_and_a_constraint_that_holds_says_its_margin() {
    let s = parse(CONSTRAINTS, Format::Toml).expect("valid");
    let truth = product(&s).violations;
    let events = recorded(CONSTRAINTS, "events_violation").events;
    let found = only(&events, Kind::Violation);
    assert_eq!(found.when, When::Between([truth[0].start, truth[0].end]));
    assert_eq!(found.craft, 1);
    let lanes = lanes(&events, Kind::Violation);
    assert_eq!((lanes[1].of.as_str(), lanes[1].events.len()), ("keepout chaser", 1));
    // 51.6 degrees in [51.5, 51.7].
    assert_eq!(lanes[0].note, "met throughout, least margin 0.1000\u{b0}");
}

#[test]
fn what_the_scenario_does_not_ask_for_is_not_computed_and_what_it_leaves_out_is_not_scheduled() {
    let events = recording("events_absent").events;
    for kind in [Kind::Mode, Kind::Level, Kind::Eclipse, Kind::Contact, Kind::Link, Kind::Violation]
    {
        let [lane] = lanes(&events, kind)[..] else { panic!("one lane") };
        assert!(lane.events.is_empty() && lane.note.starts_with("not computed: "), "{kind:?}");
    }
    for kind in [Kind::Command, Kind::Failure] {
        assert_eq!(lanes(&events, kind)[0].note, "none scheduled");
    }
}

#[test]
fn a_burn_ends_after_its_duration_or_when_the_propellant_does() {
    let start = utc("2025-06-01T16:00:00Z");
    // 20 N at 300 s: a kilogram lasts 300 * 9.80665 / 20 s.
    for (held, lasts) in [("50.0", 300.0), ("1.0", 147.099_75)] {
        let text =
            TUMBLE.replace("propellant_mass_kg = 50.0", &format!("propellant_mass_kg = {held}"));
        let events = recorded(&text, "events_burn").events;
        let burn = only(&events, Kind::Burn);
        let When::Between([Some(from), Some(to)]) = burn.when else { panic!("{burn:?}") };
        assert_eq!(from, start);
        assert!(((to - from).to_seconds() - lasts).abs() < 1e-8, "{}", to - from);
        assert_eq!(
            events.name(0, Edge::Whole),
            "maneuver of tumbler, 1.000 m/s body axes (flown: derived from the plan)"
        );
    }
}

#[test]
fn a_burn_has_what_the_one_before_it_left() {
    // Both within one output interval, from 16:00:10 for 10 s and from 16:00:30; 0.1 kg lasts 14.709975 s.
    let burn = |start, lasts| {
        format!(
            "{{ start_utc = \"2025-06-01T16:00:{start}Z\", duration_s = {lasts}, axes = \"rtn\", \
             thrust_n = [0.0, 20.0, 0.0], isp_s = 300.0 }}"
        )
    };
    let from = TUMBLE.find("burns = ").expect("has burns");
    let text = format!("{}burns = [{}, {}]\n", &TUMBLE[..from], burn(10, 10.0), burn(30, 20.0))
        .replace("propellant_mass_kg = 50.0", "propellant_mass_kg = 0.1");
    let events = recorded(&text, "events_burns").events;
    let ends = events.all.iter().filter(|e| e.kind == Kind::Burn).map(|e| match e.when {
        When::Between([Some(_), Some(end)]) => (end - utc("2025-06-01T16:00:00Z")).to_seconds(),
        other => panic!("{other:?}"),
    });
    let ends: Vec<_> = ends.collect();
    assert_eq!(ends.len(), 2);
    assert!((ends[0] - 20.0).abs() < 1e-8 && (ends[1] - 34.709_975).abs() < 1e-8, "{ends:?}");
}

#[test]
fn contacts_and_links_are_where_the_detector_is_positive_one_under_way_when_the_run_began() {
    let run = equipped("events_stretches");
    let at = |s: f64| Some(run.span().0 + s * Unit::Second);
    let of = |kind| {
        let own = run.events.all.iter().filter(move |e| e.kind == kind);
        own.map(|e| (e.craft, e.what.as_str(), e.when)).collect::<Vec<_>>()
    };
    let turin = |ends| (0, "turin", When::Between(ends));
    assert_eq!(
        of(Kind::Contact),
        [turin([None, at(1000.0)]), turin([at(2000.0), at(3000.0)]), turin([at(4000.0), None])]
    );
    let link = |ends| (0, "crosslink to chaser", When::Between(ends));
    assert_eq!(of(Kind::Link), [link([at(1000.0), at(2000.0)]), link([at(3000.0), at(4000.0)])]);
    // At 2500 s leo is in its first mode and in contact, 500 s after a begin and before an end.
    let now = at(2500.0).expect("an epoch");
    let names = run.events.under_way(0, now).into_iter().map(|k| run.events.all[k].what.as_str());
    assert_eq!(names.collect::<Vec<_>>(), ["nominal", "turin"]);
    let [last, next] = run.events.about(0, now).map(|k| Some(run.events.marks[k?].at));
    assert_eq!([last, next], [at(2400.0), at(3000.0)]);
}

#[test]
fn every_crossing_of_a_level_says_which_level_did_what() {
    let run = equipped("events_levels");
    let levels = run.events.all.iter().filter(|e| e.kind == Kind::Level);
    assert_eq!(
        levels.map(|e| e.what.as_str()).collect::<Vec<_>>(),
        [
            "battery full",
            "battery empty",
            "data storage full",
            "data storage empty",
            "temperature full",
            "temperature empty",
            "rule low"
        ]
    );
}

#[test]
fn stepping_goes_through_every_epoch_once_and_ends() {
    let run = recorded(CONSTRAINTS, "events_step");
    let (events, mut at) = (&run.events, run.span().0);
    let mut stops = vec![];
    while let Some(next) = events.step(at, false) {
        assert!(next > at);
        stops.push(next);
        at = next;
    }
    assert_eq!(stops.len(), 3);
    assert_eq!(stops[0], utc("2025-06-01T13:00:00Z"));
    assert_eq!(events.step(stops[1], true), Some(stops[0]));
    assert_eq!(events.step(stops[0], true), None);
    assert_eq!(events.at(stops[0]), 0..1);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn modes_eclipses_and_what_was_not_flown_are_as_the_run_had_them() {
    let burn = |at: &str| {
        format!(
            "{{ start_utc = \"2025-03-20T{at}Z\", duration_s = 60.0, axes = \"rtn\", \
             thrust_n = [0.0, 5.0, 0.0], isp_s = 300.0 }}"
        )
    };
    let craft = format!(
        "commands = [{{ epoch_utc = \"2025-03-20T00:10:00Z\", mode = \"safe\" }},\n\
         {{ epoch_utc = \"2025-03-20T00:20:00Z\", mode = \"nominal\" }}]\n\
         failures = [{{ epoch_utc = \"2025-03-20T00:25:30Z\", off = \"thruster\" }}]\n\
         burns = [{}, {}, {}]\n\n[spacecraft.subsystems]",
        burn("00:10:00"),
        burn("00:25:00"),
        burn("00:40:00")
    );
    let text = POWER
        .replace("propellant_mass_kg = 0.0", "propellant_mass_kg = 9.0")
        .replace("[spacecraft.subsystems]", &craft)
        .replace(
            "[[spacecraft]]",
            "[[detectors]]\neclipse = { name = \"umbra\", body = 399, shadow = \"umbra\" }\n\n\
             [[spacecraft]]",
        );
    let s = parse(&text, Format::Toml).expect("valid");
    let truth = product(&s);
    let events = recorded(&text, "events_power").events;

    let burns: Vec<_> = events.all.iter().filter(|e| e.kind == Kind::Burn).collect();
    assert_eq!(burns.iter().map(|b| b.done).collect::<Vec<_>>(), [false, true, false]);
    for (k, why) in [(0, "mode safe has no thrust"), (2, "the thruster has failed")] {
        let end = format!("(not flown: {why}; derived from the plan)");
        assert!(burns[k].what.ends_with(&end), "{}", burns[k].what);
    }
    let failed = Some(utc("2025-03-20T00:25:30Z"));
    assert_eq!(burns[1].when, When::Between([Some(utc("2025-03-20T00:25:00Z")), failed]));
    // The run burned for those 30 s and no longer: 5 N at 300 s.
    let used = 9.0 - truth.tracks[0].last().expect("rows").propellant_mass;
    assert!((used - 30.0 * 5.0 / (300.0 * 9.80665)).abs() < 1e-9, "{used}");

    // Each recorded sample is in the mode whose stretch it is in.
    let modes = &s.plan.world.config()[0].subsystems.as_ref().expect("has them").modes;
    let stretch = |at: Epoch| {
        let mut own = events.all.iter().filter(|e| e.kind == Kind::Mode);
        own.rfind(|e| matches!(e.when, When::Between([from, _]) if from.is_none_or(|f| f <= at)))
    };
    for row in &truth.tracks[0] {
        let mode = usize::from(row.subsystems.expect("has them").mode);
        assert_eq!(stretch(row.orbit.epoch).expect("one").what, modes[mode].name);
    }

    let entries = truth.events.iter().filter(|e| !e.rising).map(|e| e.state.epoch);
    let eclipses = events.all.iter().filter(|e| e.kind == Kind::Eclipse);
    let begins = eclipses.filter_map(|e| match e.when {
        When::Between([begin, end]) => {
            assert!(begin < end || end.is_none());
            begin
        }
        When::At(_) => panic!("an interval"),
    });
    assert_eq!(begins.collect::<Vec<_>>(), entries.collect::<Vec<_>>());
    let mark = events.marks.iter().find(|m| m.at == truth.events[0].state.epoch).expect("marked");
    assert_eq!(mark.place, truth.events[0].state.position);
}

#[test]
fn a_hundred_thousand_instants_and_a_thousand_intervals_fit_in_a_frame() {
    // One frame at 60 Hz for the lanes laid out and the names searched together; the best of ten, as other work runs
    // beside the tests.
    const FRAME: Duration = Duration::from_micros(16_667);
    let run = crowded("events_crowded");
    let events = &run.events;
    let counts = [Kind::Command, Kind::Eclipse].map(|kind| lanes(events, kind)[0].events.len());
    assert_eq!((counts, events.marks.len()), ([100_000, 1000], 102_000));

    let (start, end) = run.span();
    let total = (end - start).to_seconds();
    let rows = Row::of(events, start, total);
    let names = Names::new(events.mark_names());
    let mut near = Window::new(total);
    near.zoom(10.0 / total, 40_000.0);
    for window in [Window::new(total), near] {
        let mut shown = 0;
        let took = (0..10).map(|_| {
            let from = Instant::now();
            let items = rows.iter().map(|row| row.items(&window, 1700.0));
            shown = items.flatten().map(|item| item.count).sum::<usize>();
            assert_eq!(names.find("leo ecl beg", 0).len(), 1000);
            from.elapsed()
        });
        let best = took.min().expect("ten");
        println!("laid out {shown} and searched 102000 in {best:?}");
        assert!(best < FRAME, "{best:?}");
        // The maneuver of `leo-24h` is gone, the 1e5 and the 1e3 are all there or, near, the commands
        // every 0.8 s from 39 995.4 s to 40 005.4 s and no eclipse.
        assert_eq!(shown, if window.is_whole() { 101_000 } else { 12 });
    }
}
