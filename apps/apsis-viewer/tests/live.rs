//! A live session through the interface: what a real one computed is published as each test needs it.

mod common;
mod window;

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::Quantity;
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_net::session::{Drafts, Parts, Prediction, Session};
use apsis_sim::constraint::Violation;
use apsis_sim::run::{Plan, RunError};
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::{schedule::Event, snapshot::SnapshotError, snapshot::digest, twin::Input};
use apsis_sim::{world::SpacecraftId, world::World};
use apsis_viewer::alerts::Level;
use apsis_viewer::events::Kind;
use apsis_viewer::gui::{Aim, App, picture};
use apsis_viewer::inspect::inspect;
use apsis_viewer::objects::Object;
use apsis_viewer::recording::Recording;
use apsis_viewer::source::{Live, Planned, State, Uncounted};
use common::{cost::cost, subsystems};
use eframe::egui::{Key, Modifiers, Role, Shape, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT as _, Queryable as _};
use hifitime::{Epoch, Unit};
use nalgebra::Matrix6;
use std::fs::File;
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant};
use tokio::sync::watch;
use window::{ask, field, press, strip_says};

/// Six hours of leo and chaser, a maneuver after one; keepout is violated, tilt is not.
const CONSTRAINTS: &str = include_str!("../../../scenarios/leo-constraints.toml");

fn scenario(text: &str) -> Scenario {
    parse(text, Format::Toml).expect("valid")
}

fn null() -> File {
    File::create("/dev/null").expect("opens")
}

/// Polls `live` until all it was fed is done; the bound only stops a hang.
fn settle(live: &mut Live) {
    let deadline = Instant::now() + Duration::from_secs(15);
    while !live.settled() {
        live.poll();
        assert!(Instant::now() < deadline, "no prediction");
        std::thread::yield_now();
    }
}

/// Leo at 13:30 as it is predicted.
fn estimate(live: &Live) -> Input {
    let at = live.shown.now() + 5400 * Unit::Second;
    let mut samples = live.shown.prediction.iter().flat_map(|p| &p.samples);
    let world = samples.find(|w| w.spacecraft[0].orbit.epoch == at).expect("a sample");
    given(0, world.spacecraft[0].orbit)
}

fn given(id: u32, state: CartesianState) -> Input {
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let given = EstimatedState { state, covariance, provenance: Provenance::Given };
    Input::Estimate(SpacecraftId(id), given)
}

/// A maneuver at 14:00 of a speed whose square overflows: the run cannot go on past it.
fn overflow(live: &Live) -> Input {
    let epoch = live.shown.now() + 7200 * Unit::Second;
    let delta_v = [1e200, 0.0, 0.0].into();
    let maneuver = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
    Input::Schedule(Event::Maneuver(SpacecraftId(0), maneuver))
}

/// The plan and the finished prediction of a real session on `text`, after `input` if there is one.
fn computed(text: &str, input: Option<fn(&Live) -> Input>) -> (Planned, Parts) {
    let mut live = Live::open(scenario(text), null()).1;
    settle(&mut live);
    if let Some(input) = input {
        live.feed(vec![input(&live)], usize::MAX);
        settle(&mut live);
    }
    let shown = (live.shown.plan.clone(), live.shown.prediction.clone());
    live.close().expect("recorded");
    shown
}

/// A session that publishes what a test gives it.
struct Stage {
    plan: watch::Sender<Planned>,
    parts: watch::Sender<Parts>,
    /// Ends the session.
    end: mpsc::Sender<Result<(), SnapshotError>>,
    live: Live,
    _inputs: tokio::sync::mpsc::Receiver<(Input, Option<apsis_net::session::Reply>)>,
}

fn stage(text: &str, plan: &Planned) -> Stage {
    let (inputs, taken) = tokio::sync::mpsc::channel(1);
    let (plan, estimate) = watch::channel(plan.clone());
    let (parts, prediction) = watch::channel(Parts::default());
    let (end, ended) = mpsc::channel::<Result<(), SnapshotError>>();
    let live = Live::of(Session {
        inputs,
        estimate,
        prediction,
        drafts: Drafts::default(),
        thread: std::thread::spawn(move || ended.recv().unwrap_or(Ok(()))),
        scenario: Arc::new(scenario(text)),
    });
    Stage { plan, parts, end, live, _inputs: taken }
}

impl Stage {
    fn publish(&mut self, parts: &[Arc<Prediction>]) -> Recording {
        self.parts.send(parts.into()).expect("followed");
        self.shown()
    }

    fn shown(&mut self) -> Recording {
        self.live.poll();
        Recording::live("live".to_owned(), &self.live)
    }

    /// Ends the session, whose record could not be kept.
    fn fail(&mut self, why: SnapshotError) -> Recording {
        self.end.send(Err(why)).expect("runs");
        let deadline = Instant::now() + Duration::from_secs(15);
        while self.live.shown.live.as_ref().is_some_and(|health| health.ended.is_none()) {
            self.live.poll();
            assert!(Instant::now() < deadline, "never ends");
            std::thread::yield_now();
        }
        self.shown()
    }
}

fn full() -> SnapshotError {
    SnapshotError::Io(std::io::Error::other("the disk is full"))
}

fn window(run: Recording) -> Harness<'static, App> {
    let at = run.now;
    let mut window = Harness::builder()
        .with_size(vec2(1920.0, 1080.0))
        .build_ui_state(|ui, app: &mut App| app.frame(ui), App::open(run, at, Aim::default()));
    window.run_steps(2);
    window
}

fn renew(window: &mut Harness<App>, run: Recording) {
    window.state_mut().renew(run);
    window.run_steps(2);
}

/// The timeline's row of what is known when.
fn states(window: &Harness<App>) -> String {
    window.get_by_label_contains("states: ").value().expect("text")
}

/// The end of `parts`.
fn reach(parts: &[Arc<Prediction>]) -> Epoch {
    let last = parts.iter().rev().find_map(|p| p.last.as_ref().or(p.samples.last()));
    last.expect("a state").spacecraft[0].orbit.epoch
}

/// A copy of `part`, which is not the last, as [`Prediction`] is not `Clone`.
fn copy(part: &Prediction) -> Prediction {
    Prediction {
        provenance: part.provenance,
        samples: part.samples.clone(),
        events: part.events.clone(),
        violations: part.violations.clone(),
        open: part.open.clone(),
        least: part.least.clone(),
        stop: None,
        changes: part.changes.clone(),
        outcomes: part.outcomes.clone(),
        last: part.last.clone(),
    }
}

/// Whether the scene, which is left of the panels, has a text painted that contains `text`.
fn scene_says(window: &Harness<App>, text: &str) -> bool {
    let scene = window.get_by_role(Role::Image).rect();
    window.output().shapes.iter().any(|clipped| match &clipped.shape {
        Shape::Text(shape) => scene.contains(shape.pos) && shape.galley.text().contains(text),
        _ => false,
    })
}

/// The label of the only button that has `text` in it.
fn row(window: &Harness<App>, text: &str) -> String {
    let rows = window.get_all_by_role(Role::Button);
    let mut labels = rows.filter_map(|node| node.accesskit_node().label());
    labels.find(|label| label.contains(text)).unwrap_or_else(|| panic!("no row {text}"))
}

#[test]
fn a_predictions_parts_show_as_they_are_published_and_join_to_the_finished_one() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut stage = stage(CONSTRAINTS, &plan);
    let mut window = window(stage.shown());
    window.get_by_label("No part of the prediction is out yet");
    assert_eq!(states(&window), "states: predicted, from NOW; not predicted yet");
    let start = stage.live.shown.now();
    for count in [1, parts.len() / 3, parts.len() / 2] {
        let run = stage.publish(&parts[..count]);
        let to = reach(&parts[..count]);
        assert_eq!((run.span(), run.reach()), ((start, to), to));
        let samples: usize = parts[..count].iter().map(|p| p.samples.len()).sum();
        // The plan's start is a state too.
        assert_eq!(run.states(), samples + 1);
        renew(&mut window, run);
        let shown = apsis_viewer::format::elapsed((to - start).to_seconds());
        assert!(strip_says(&window, &format!("predicted to T+{shown} so far")));
        assert_eq!(states(&window), "states: predicted, from NOW; not predicted yet");
    }
    let joined = stage.publish(&parts);
    // At once, by a viewer that saw no part before.
    let whole = self::stage(CONSTRAINTS, &plan).publish(&parts);
    assert_eq!((&joined.events.all, &joined.board.rows), (&whole.events.all, &whole.board.rows));
    assert_eq!((joined.states(), joined.reach()), (whole.states(), whole.planned));
    renew(&mut window, joined);
    assert!(strip_says(&window, "predicted to the end"));
    assert_eq!(states(&window), "states: predicted, from NOW");
}

/// What the timeline says while the first part of the plan ahead is of an outdated prediction.
const OUTDATED: &str = "states: past, as predicted then; predicted, from NOW; OUTDATED, by a plan \
                        before; not predicted yet";

/// A session after an estimate at 13:30 of which no part is out, that showed the whole prediction before it at its
/// start; and the prediction to come.
fn updated() -> (Stage, Harness<'static, App>, Parts) {
    let (first, old) = computed(CONSTRAINTS, None);
    let (second, new) = computed(CONSTRAINTS, Some(estimate));
    let mut stage = stage(CONSTRAINTS, &first);
    let mut window = window(stage.publish(&old));
    assert!(strip_says(&window, "NOW, AS ESTIMATED"));
    stage.plan.send(second).expect("followed");
    renew(&mut window, stage.shown());
    (stage, window, new)
}

#[test]
fn a_prediction_is_outdated_as_soon_as_the_estimate_is_in() {
    let (_stage, mut window, _) = updated();
    // The cursor stays at now, which is the estimate itself.
    assert_eq!(field(&window, "UTC"), "2025-06-01 13:30:00.000");
    assert!(strip_says(&window, "NOW, AS ESTIMATED") && strip_says(&window, "no prediction yet"));
    window.get_by_label("OUTDATED: the latest plan has no prediction yet");
    assert_eq!(states(&window), OUTDATED);
    press(&mut window, Modifiers::NONE, Key::End);
    assert!(strip_says(&window, "OUTDATED PREDICTION"));
}

#[test]
fn an_outdated_prediction_is_shown_as_such_until_its_successor_covers_it() {
    let (mut stage, mut window, new) = updated();
    let (plan, half) = (stage.live.shown.plan.1, &new[..new.len() / 3]);
    let (run, to) = (stage.publish(half), reach(half));
    for (at, latest, state) in [
        (run.now - 1 * Unit::Second, false, Some(State::Past)),
        (to, true, Some(State::Predicted)),
        (to + 1 * Unit::Second, false, Some(State::Outdated)),
    ] {
        assert_eq!((run.span_at(at).plan.1 == plan, run.state(at)), (latest, state));
    }
    let after = run.events.all.iter().filter(|event| event.at() > to);
    assert!(after.map(|event| event.state).eq([State::Outdated]), "the violation goes on in it");
    renew(&mut window, run);
    assert_eq!(states(&window), OUTDATED);
    press(&mut window, Modifiers::NONE, Key::End);
    assert!(strip_says(&window, "OUTDATED PREDICTION"));
    press(&mut window, Modifiers::NONE, Key::N);
    assert!(!strip_says(&window, "OUTDATED"));

    renew(&mut window, stage.publish(&new));
    assert_eq!(states(&window), "states: past, as predicted then; predicted, from NOW");
    assert!(window.query_all_by_label_contains("outdated prediction").next().is_none());
}

#[test]
fn a_maneuver_is_planned_until_it_is_predicted_and_stays_as_predicted_after_an_estimate() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let said = |run: &Recording| {
        let own = run.events.all.iter().filter(|event| event.kind == Kind::Maneuver);
        own.map(|event| (event.state, event.what.clone())).collect::<Vec<_>>()
    };
    let mut early = stage(CONSTRAINTS, &plan);
    let planned = "2.000 m/s RTN (planned: past what is predicted)".to_owned();
    assert_eq!(said(&early.publish(&parts[..1])), [(State::Predicted, planned)]);
    let predicted = "2.000 m/s RTN (predicted: applied)".to_owned();
    assert_eq!(said(&early.publish(&parts)), [(State::Predicted, predicted.clone())]);
    // The estimate at 13:30 is after it: the new plan does not have it.
    let (mut stage, window, _) = updated();
    let run = stage.shown();
    assert_eq!(said(&run), [(State::Past, predicted)]);
    window.get_by_label("maneuver chaser");
    // Between the two samples about it the speed steps by all of it, as nothing but it does.
    let at = plan.0.schedule.events()[0].epoch();
    let speed = |by: i64| run.at(at + by * Unit::Millisecond)[1].velocity.norm();
    assert!((speed(1) - speed(-1) - 2.0).abs() < 0.05, "{}", speed(1) - speed(-1));
}

#[test]
fn a_violation_under_way_at_an_estimate_is_one_alert_from_its_begin() {
    let after = |live: &Live| match estimate(live) {
        Input::Estimate(id, given) => {
            let at = given.state.epoch + 1800 * Unit::Second;
            let mut samples = live.shown.prediction.iter().flat_map(|p| &p.samples);
            let world = samples.find(|w| w.spacecraft[0].orbit.epoch == at).expect("a sample");
            Input::Estimate(id, EstimatedState { state: world.spacecraft[0].orbit, ..given })
        }
        other => other,
    };
    let (first, old) = computed(CONSTRAINTS, None);
    let (second, new) = computed(CONSTRAINTS, Some(after));
    let mut stage = stage(CONSTRAINTS, &first);
    let before = stage.publish(&old);
    let begin = before.events.all[before.alerts.all[0].event].at();
    stage.plan.send(second).expect("followed");
    let run = stage.publish(&new);
    assert!(begin < run.now, "under way then");
    let [alert] = run.alerts.all[..] else { panic!("{:?}", run.alerts.all) };
    let event = &run.events.all[alert.event];
    assert_eq!((event.at(), alert.level), (begin, Level::Warning));
    assert!(event.end() > run.now + 1800 * Unit::Second, "{:?}", event.when);
}

#[test]
fn an_event_published_after_the_window_opened_is_found_and_drawn_and_a_choice_stays() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut stage = stage(CONSTRAINTS, &plan);
    let mut window = window(stage.publish(&parts[..1]));
    let begins = "violation of chaser begins, keepout";
    ask(&mut window, "violation begins");
    window.get_by_label("nothing in this run is called 'violation begins'");
    assert!(!scene_says(&window, begins));
    // The open palette finds it as soon as it is there, and goes to it.
    renew(&mut window, stage.publish(&parts));
    window.get_by_label_contains(begins);
    assert!(scene_says(&window, begins));
    press(&mut window, Modifiers::NONE, Key::Enter);
    let start = parts.iter().find_map(|p| p.violations.first()?.start).expect("a violation");
    assert_eq!(field(&window, "UTC"), apsis_viewer::format::utc(start));
    assert!(strip_says(&window, begins));

    // Two earlier events move the place of the one chosen among the marks and among what is found.
    ask(&mut window, "chaser keepout");
    press(&mut window, Modifiers::NONE, Key::ArrowDown);
    let mut last = copy(&parts[0]);
    last.violations = vec![Violation {
        constraint: 1,
        start: Some(start - 600 * Unit::Second),
        end: Some(start - 300 * Unit::Second),
        worst: -1.0,
        at: start - 300 * Unit::Second,
    }];
    let mut more = parts.to_vec();
    more.insert(1, Arc::new(last));
    renew(&mut window, stage.publish(&more));
    press(&mut window, Modifiers::NONE, Key::Enter);
    let end = parts.iter().find_map(|p| p.violations.first()?.end).expect("a violation");
    assert_eq!(field(&window, "UTC"), apsis_viewer::format::utc(end));
}

#[test]
fn the_boards_least_margin_is_the_least_over_the_parts() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut stage = stage(CONSTRAINTS, &plan);
    // Published out of what a run gives, whose margins only fall: a part with a higher least than the one before.
    let mut parts: Vec<_> = parts[..3].iter().map(|part| copy(part)).collect();
    let at = reach(&[Arc::new(copy(&parts[0]))]);
    for (part, (tilt, keepout)) in parts.iter_mut().zip([(0.001, 50.0), (0.0005, -250.0)]) {
        part.least = vec![Some((tilt, at)), Some((keepout, at))];
    }
    parts[2].least = vec![Some((0.002, at)), Some((900.0, at))];
    let parts: Vec<_> = parts.into_iter().map(Arc::new).collect();
    let mut window = window(stage.publish(&parts[..1]));
    // In degrees and km, the lowest number first.
    let order = |window: &Harness<App>| {
        let [tilt, keepout] = ["tilt leo: ", "keepout chaser: "].map(|name| {
            let label = row(window, name);
            window.get_by_role_and_label(Role::Button, &label).rect().min.y
        });
        keepout < tilt
    };
    assert!(order(&window), "0.050 km is less than 0.0573 degrees");
    assert!(row(&window, "keepout chaser: ").contains("met, least margin 0.050 km at T+0d"));
    renew(&mut window, stage.publish(&parts[..3]));
    assert!(row(&window, "keepout chaser: ").contains("VIOLATED, least margin -0.250 km at T+0d"));
    assert!(row(&window, "tilt leo: ").contains("met, least margin 0.0286 \u{b0} at T+0d"));
    assert!(order(&window));
}

#[test]
fn an_alert_goes_to_its_instant_and_selects_its_spacecraft() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut window = window(stage(CONSTRAINTS, &plan).publish(&parts));
    let start = parts.iter().find_map(|p| p.violations.first()?.start).expect("a violation");
    let label = row(&window, "CAUTION violation of chaser, keepout");
    assert!(!strip_says(&window, "violation of chaser begins"));
    window.get_by_role_and_label(Role::Button, &label).click();
    window.run_steps(2);
    assert_eq!(field(&window, "UTC"), apsis_viewer::format::utc(start));
    assert!(strip_says(&window, "violation of chaser begins, keepout"));
    ask(&mut window, "");
    window.get_by_label("selected: chaser");
    press(&mut window, Modifiers::NONE, Key::Escape);
    // The board's, and back to now.
    let worst = row(&window, "keepout chaser: VIOLATED");
    window.get_by_role_and_label(Role::Button, &worst).click();
    window.run_steps(2);
    let (_, at) = parts.last().expect("parts").least[1].expect("a margin");
    assert_eq!(field(&window, "UTC"), apsis_viewer::format::utc(at));
    press(&mut window, Modifiers::NONE, Key::N);
    assert_eq!(field(&window, "UTC"), "2025-06-01 12:00:00.000");
    // Each panel has its key.
    for (key, title) in [(Key::B, "MARGINS"), (Key::A, "ALERTS")] {
        window.get_by_label(title);
        press(&mut window, Modifiers::NONE, key);
        assert!(window.query_by_label(title).is_none());
        press(&mut window, Modifiers::NONE, key);
        window.get_by_label(title);
    }
}

/// Steps `window` until a frame shows `text` and twice more, for as long as a hang may take; returns the cost of the
/// worst of these frames.
fn step_until(window: &mut Harness<App>, text: &str) -> Duration {
    let deadline = Instant::now() + Duration::from_secs(30);
    let mut worst = Duration::ZERO;
    while window.query_all_by_label_contains(text).next().is_none() {
        assert!(Instant::now() < deadline, "never: {text}");
        worst = worst.max(cost(|| window.step()));
        std::thread::sleep(Duration::from_millis(1));
    }
    (0..2).map(|_| cost(|| window.step())).fold(worst, Duration::max)
}

/// `part` with `count` changes of leo's, one each `apart` s from `start` on.
fn flood(part: &Prediction, start: Epoch, count: i32, apart: f64) -> Arc<Prediction> {
    let changes = (0..count).map(|k| Change {
        spacecraft: SpacecraftId(0),
        epoch: start + f64::from(k) * apart * Unit::Second,
        crossing: Crossing::Full(Quantity::Data),
        mode: 0,
    });
    Arc::new(Prediction { changes: changes.collect(), ..copy(part) })
}

#[test]
fn every_frame_is_in_time_while_floods_of_a_hundred_thousand_alerts_come_and_after() {
    // At 60 Hz, in CPU time of the thread that lays a frame out: the worst frame, not the best.
    const FRAME: Duration = Duration::from_micros(16_667);
    const FLOOD: i32 = 100_000;
    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut stage = stage(CONSTRAINTS, &plan);
    let start = stage.live.shown.now();
    let mut window = window(stage.publish(&parts[..1]));
    // All that is made from a run: four viewports, a plot, and the palette open on what every alert is called.
    for text in ["new viewport", "new viewport", "new viewport", "plot altitude"] {
        window.state_mut().perform(text).expect("done");
    }
    window.run_steps(2);
    ask(&mut window, "data storage");
    let Stage { parts: published, end, live, plan: _plan, _inputs } = stage;
    let send = |shown: usize, count: i32, apart: f64| {
        let mut all = parts[..shown].to_vec();
        all[0] = flood(&parts[0], start, count, apart);
        published.send(all.into()).expect("followed");
        format!("{count} status")
    };
    // The first is there before the session is followed.
    let mut text = send(2, FLOOD, 1e-4);
    window.state_mut().follow(live);
    let mut floods = vec![];
    for (count, shown) in (FLOOD + 1..).zip(3..=11) {
        floods.push(step_until(&mut window, &text));
        text = send(shown, count, 1e-4);
    }
    floods.push(step_until(&mut window, &text));
    // Along all of the prediction, where they are apart in the scene and in the lane.
    let text = send(parts.len(), FLOOD + 20, 0.2);
    floods.push(step_until(&mut window, &text));
    let idle: Vec<_> = (0..20).map(|_| cost(|| window.step())).collect();
    let [flood, idle] = [floods, idle].map(|all| {
        println!("{all:?}");
        all.into_iter().max().expect("frames")
    });
    println!("the worst frame of the floods {flood:?}, idle {idle:?}");
    assert!(flood < FRAME && idle < FRAME, "{flood:?}, {idle:?}");
    drop(end);
}

#[test]
fn what_goes_wrong_is_said_where_it_happens() {
    let (plan, parts) = computed(CONSTRAINTS, Some(overflow));
    let why = match &parts.last().expect("a part").stop {
        Some(Err(why)) => why.to_string(),
        other => panic!("{other:?}"),
    };
    let mut stage = stage(CONSTRAINTS, &plan);
    let mut window = window(stage.publish(&parts));
    window.get_by_label("PREDICTION FAILED");
    window.get_by_label(&format!("PREDICTION FAILED: {why}"));
    let failed = "states: predicted, from NOW; NOT PREDICTED, the prediction failed";
    assert_eq!(states(&window), failed);
    // What came before it stays, and its margins.
    assert!(row(&window, "keepout chaser: ").contains("least margin"));
    press(&mut window, Modifiers::NONE, Key::End);
    assert!(strip_says(&window, "PREDICTED"));
    assert_eq!(field(&window, "UTC"), apsis_viewer::format::utc(reach(&parts)));

    // The session ends, by itself or as its record cannot be kept; what it published stays.
    let text = format!("its record: {}", full());
    renew(&mut window, stage.fail(full()));
    window.get_by_label("SESSION ENDED");
    assert!(strip_says(&window, &text));
    assert_eq!(states(&window), failed);

    let none = include_str!("../../../scenarios/leo-24h.toml");
    let (plan, parts) = computed(none, None);
    let window = self::window(self::stage(none, &plan).publish(&parts));
    let absent = "not computed: the scenario has no constraints";
    let board = window.get_by_label("MARGINS").rect();
    let below = |node: &egui_kittest::Node<'_>| {
        node.rect().min.x > board.min.x - 20.0 && node.rect().min.y < board.max.y + 60.0
    };
    assert!(window.get_all_by_label(absent).any(|node| below(&node)));
    window.get_by_label_contains("none: no violation");
}

#[test]
fn a_refused_estimate_is_said_and_the_plan_stays() {
    let mut live = Live::open(scenario(CONSTRAINTS), null()).1;
    settle(&mut live);
    let first = live.shown.plan.1;
    let state = live.shown.plan.0.world.state().spacecraft[0].orbit;
    // Of a spacecraft that is not there.
    live.feed(vec![given(9, state)], usize::MAX);
    settle(&mut live);
    let refused = live.shown.live.as_ref().and_then(|health| health.refused.clone());
    let refused = refused.expect("refused");
    assert!(refused.starts_with("input 1 was refused: "), "{refused}");
    assert_eq!(live.shown.plan.1, first);
    let window = window(Recording::live("live".to_owned(), &live));
    assert!(strip_says(&window, &refused));
    live.close().expect("recorded");
}

#[test]
fn a_real_session_that_is_followed_shows_its_prediction_to_the_end() {
    let live = Live::open(scenario(CONSTRAINTS), null()).1;
    let mut window = window(Recording::live("live".to_owned(), &live));
    window.state_mut().follow(live);
    step_until(&mut window, "predicted to the end");
    assert_eq!(states(&window), "states: predicted, from NOW");
    row(&window, "keepout chaser: VIOLATED");
}

/// Makes `window` as narrow as a small laptop's half.
fn narrow(window: &mut Harness<App>) {
    window.set_size(vec2(1000.0, 700.0));
    window.run_steps(3);
}

/// Whether a text with `text` in it is painted whole: neither shortened nor outside of what it is clipped to.
fn painted(window: &Harness<App>, text: &str) -> bool {
    window.output().shapes.iter().any(|clipped| match &clipped.shape {
        Shape::Text(shape) => {
            let (seen, all) = (clipped.clip_rect.expand(1.0), shape.visual_bounding_rect());
            let whole = !shape.galley.elided && seen.contains_rect(all);
            whole && all.max.x <= 1000.0 && shape.galley.text().contains(text)
        }
        _ => false,
    })
}

#[test]
fn a_narrow_window_says_whole_what_was_refused_how_the_session_ended_and_how_far_it_predicted() {
    let mut live = Live::open(scenario(CONSTRAINTS), null()).1;
    settle(&mut live);
    let state = live.shown.plan.0.world.state().spacecraft[0].orbit;
    live.feed(vec![given(9, state)], usize::MAX);
    settle(&mut live);
    let refused = live.shown.live.as_ref().and_then(|health| health.refused.clone());
    let mut refusal = window(Recording::live("live".to_owned(), &live));
    live.close().expect("recorded");
    narrow(&mut refusal);
    for text in
        [&refused.expect("refused"), "predicted to the end  |  1 alert: 0 warning, 1 caution"]
    {
        assert!(strip_says(&refusal, text) && painted(&refusal, text), "{text}");
    }
    // What is typed and refused, too.
    window::type_over(&mut refusal, "UTC", "2026-01-01 00:00");
    assert!(painted(&refusal, "2026-01-01 00:00 is outside the run"));

    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut stage = stage(CONSTRAINTS, &plan);
    let mut window = window(stage.publish(&parts[..20]));
    narrow(&mut window);
    let start = stage.live.shown.now();
    let to = apsis_viewer::format::elapsed((reach(&parts[..20]) - start).to_seconds());
    assert!(painted(&window, &format!("predicted to T+{to} so far  |  0 alerts: ")));
    renew(&mut window, stage.fail(full()));
    let record = format!("its record: {}", full());
    for text in ["SESSION ENDED", &record, &format!("predicted to T+{to} only  |  0 alerts: ")] {
        assert!(strip_says(&window, text) && painted(&window, text), "{text}");
    }
}

#[test]
fn nothing_is_to_come_when_the_session_ends_before_its_prediction() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    // With a part out, and before the first.
    for count in [20, 0] {
        let mut stage = stage(CONSTRAINTS, &plan);
        let mut window = window(stage.publish(&parts[..count]));
        assert!(window.query_all_by_label_contains(" yet").next().is_some());
        renew(&mut window, stage.fail(full()));
        // Plays on at the end.
        press(&mut window, Modifiers::NONE, Key::End);
        press(&mut window, Modifiers::NONE, Key::Space);
        for text in [" yet", "Least so far", "so far  |", "to come", "waiting"] {
            let said = window.query_all_by_label_contains(text).next().is_some();
            assert!(!said, "{text}, with {count} parts");
        }
        assert_eq!(
            states(&window),
            "states: predicted, from NOW; NOT PREDICTED, the session ended"
        );
        assert!(strip_says(&window, "at the end: the session ended"));
        window.get_by_label_contains("PREDICTION STOPPED: the session ended; the plan ends at T+");
        window.get_by_label(if count == 0 {
            "none: the latest plan has no prediction"
        } else {
            "none up to where the prediction stopped"
        });
        ask(&mut window, "2025-06-01 17:00");
        window.get_by_label("2025-06-01 17:00 is not predicted: the session ended");
    }
}

#[test]
fn a_session_that_ended_before_its_prediction_has_the_same_picture_twice() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut stage = stage(CONSTRAINTS, &plan);
    stage.publish(&parts[..60]);
    stage.fail(full());
    let mut draw = || {
        let run = stage.shown();
        let (at, aim) = (run.now, Aim { width: Some(1000.0), ..Aim::default() });
        picture::render(&mut App::open(run, at, aim), [1000, 700]).expect("drawn")
    };
    let first = draw();
    assert!(first == draw());
    std::fs::write(concat!(env!("CARGO_TARGET_TMPDIR"), "/live-ended.png"), first)
        .expect("written");
}

#[test]
fn a_plan_that_cannot_be_predicted_says_why_where_no_prediction_is() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let mut stage = stage(CONSTRAINTS, &plan);
    let mut window = window(stage.shown());
    assert!(strip_says(&window, "no prediction yet"));
    // As the session publishes a plan without a fork.
    let part = Prediction {
        samples: vec![],
        violations: vec![],
        open: vec![],
        least: vec![],
        stop: Some(Err(RunError::InvalidPlan)),
        ..copy(&parts[0])
    };
    renew(&mut window, stage.publish(&[Arc::new(part)]));
    let why = RunError::InvalidPlan;
    assert!(strip_says(&window, &format!("no prediction: {why}")));
    assert!(!strip_says(&window, "no prediction yet") && !strip_says(&window, "predicted to"));
    window.get_by_label(&format!("PREDICTION FAILED: {why}"));
    window.get_by_label("No part of the prediction came out");
}

/// What the inspector has of spacecraft `id` in the field `name`.
fn read(run: &Recording, id: usize, name: &str, at: Epoch) -> String {
    let sections = inspect(run, Object::Craft(id), at, &run.at(at));
    let field = sections.iter().flat_map(|s| &s.fields).find(|f| f.name == name);
    field.unwrap_or_else(|| panic!("no {name}")).value.shown().0
}

#[test]
fn the_inspector_marks_what_only_an_outdated_prediction_has_and_does_not_count_it() {
    let (mut stage, _window, new) = updated();
    let run = stage.shown();
    let next = read(&run, 1, "next", run.now);
    assert!(next.contains(" outdated prediction: violation begins, keepout"), "{next}");
    let [alert] = run.alerts.all[..] else { panic!("{:?}", run.alerts.all) };
    let within = alert.at + 60 * Unit::Second;
    let under_way = read(&run, 1, "violation", within);
    assert!(under_way.starts_with("under way: outdated prediction: keepout"), "{under_way}");
    let only = ", 1 only in outdated predictions";
    assert_eq!(read(&run, 1, "keepout", run.now), format!("not predicted yet{only}"));

    // One violation across where the latest has got to.
    let count = (1..new.len()).find(|n| reach(&new[..*n]) > within).expect("a part after it");
    let run = stage.publish(&new[..count]);
    assert_eq!(read(&run, 1, "keepout", run.now), "violated 1 times in this run");
    // And one that only another start of the count has cleared.
    let violation = Violation {
        constraint: 1,
        start: Some(run.now + 60 * Unit::Second),
        end: Some(run.now + 120 * Unit::Second),
        worst: -1.0,
        at: run.now + 90 * Unit::Second,
    };
    stage.live.shown.uncounted.push(Uncounted { violation, since: run.now });
    let run = stage.shown();
    let counted = format!("violated 1 times in this run{only}");
    assert_eq!(read(&run, 1, "keepout", run.now), counted);
}

/// `plan` and `parts`, its prediction, if leo had subsystems, whose first mode is `nominal`.
fn with_modes(plan: &Planned, parts: &[Arc<Prediction>]) -> (Planned, Vec<Arc<Prediction>>) {
    let (mut config, mut state) = (plan.0.world.config().to_vec(), plan.0.world.state().clone());
    config[0].subsystems = Some(subsystems());
    let levels = (Some(540_000.0), Some(0.0), Some(290.0));
    let (energy, data, temperature) = levels;
    let first = apsis_core::subsystem::SubsystemState { mode: 0, energy, data, temperature };
    state.spacecraft[0].subsystems = Some(first);
    let world = World::new(config.into(), state).expect("consistent");
    let own = Plan { world, ..plan.0.clone() };
    let origin = digest(&own, &()).expect("serialises");
    let part = |part: &Arc<Prediction>| {
        let mut part = Prediction { stop: Some(Ok(())), ..copy(part) };
        part.provenance.origin.plan = origin;
        Arc::new(part)
    };
    (Arc::new((own, origin)), parts.iter().map(part).collect())
}

#[test]
fn the_inspector_marks_the_mode_of_an_outdated_prediction() {
    let (first, old) = computed(CONSTRAINTS, None);
    let (first, old) = with_modes(&first, &old);
    let (second, _) = with_modes(&computed(CONSTRAINTS, Some(estimate)).0, &[]);
    let mut stage = stage(CONSTRAINTS, &first);
    let run = stage.publish(&old);
    let later = run.now + 7200 * Unit::Second;
    assert_eq!(read(&run, 0, "mode", later), "nominal");
    stage.plan.send(second).expect("followed");
    let run = stage.shown();
    assert_eq!(read(&run, 0, "mode", run.now), "nominal");
    assert_eq!(read(&run, 0, "mode", later), "outdated prediction: nominal");
}

#[test]
fn a_violation_cut_where_the_latest_prediction_has_got_to_is_one_alert_that_stays_in_its_place() {
    // The latest has it under way too, or not at all.
    for both in [true, false] {
        let (mut stage, _window, new) = updated();
        let run = stage.shown();
        let [outdated] = run.alerts.all[..] else { panic!("{:?}", run.alerts.all) };
        let end = run.events.all[outdated.event].end();
        let new: Vec<_> = new
            .iter()
            .map(|part| {
                let open = if both { part.open.clone() } else { vec![] };
                Arc::new(Prediction { open, ..copy(part) })
            })
            .collect();
        let inside = |n: &usize| {
            let to = reach(&new[..*n]);
            to > outdated.at + 600 * Unit::Second && to < end - 600 * Unit::Second
        };
        let counts: Vec<_> = (1..new.len()).filter(inside).step_by(10).collect();
        assert!(counts.len() > 2, "{counts:?}");
        for count in counts {
            let run = stage.publish(&new[..count]);
            let [alert] = run.alerts.all[..] else { panic!("{:?}", run.alerts.all) };
            // Both plans go through the same states, to the metre.
            assert!((alert.at - outdated.at).abs() < 1 * Unit::Second, "{:?}", alert.at);
            let event = &run.events.all[alert.event];
            let state = if both { State::Predicted } else { State::Outdated };
            assert_eq!(event.state, state);
            let tail = run.events.all.iter().rfind(|e| e.kind == Kind::Violation).expect("one");
            assert_eq!((tail.state, tail.end()), (State::Outdated, end));
            let says = if both { "going on from where the newer" } else { "begun at T+0d 01:3" };
            assert!(tail.what.contains(says), "{}", tail.what);
        }
    }
}

#[test]
fn a_violation_whose_begin_no_prediction_has_says_so_in_every_state() {
    const UNKNOWN: &str = "already: its begin is not known";
    let (first, old) = computed(CONSTRAINTS, None);
    let (second, _) = computed(CONSTRAINTS, Some(estimate));
    let mut stage = stage(CONSTRAINTS, &first);
    let start = stage.live.shown.now();
    // Of the tilt, which is met.
    let violation = Violation {
        constraint: 0,
        start: None,
        end: Some(start + 4 * Unit::Hour),
        worst: -0.1,
        at: start + 3 * Unit::Hour,
    };
    let mut old = old.to_vec();
    old[0] = Arc::new(Prediction { violations: vec![violation], ..copy(&old[0]) });
    let of = |run: &Recording| -> Vec<_> {
        let own = run.events.all.iter().filter(|e| e.kind == Kind::Violation && e.craft == 0);
        own.map(|e| (e.state, e.what.contains(UNKNOWN))).collect()
    };
    let run = stage.publish(&old);
    assert_eq!(of(&run), [(State::Predicted, true)]);
    assert_eq!(run.alerts.all[0].at, start, "not at its worst");
    stage.plan.send(second).expect("followed");
    stage.live.poll();
    // What goes on in the outdated prediction has its begin in the past's.
    assert_eq!(of(&stage.shown()), [(State::Past, true), (State::Outdated, false)]);
    stage.live.shown.uncounted.push(Uncounted { violation, since: start });
    let run = stage.shown();
    assert!(of(&run).contains(&(State::Outdated, true)));
}

#[test]
fn a_violation_that_is_open_is_an_alert_at_its_begin_from_the_first_part_that_has_it() {
    let (plan, parts) = computed(CONSTRAINTS, None);
    let begin = parts.iter().find_map(|p| p.violations.first()?.start).expect("a violation");
    let mut stage = stage(CONSTRAINTS, &plan);
    let first = parts.iter().position(|p| !p.open.is_empty()).expect("open at a part's end");
    for count in [first, first + 1, first + 10] {
        let run = stage.publish(&parts[..count]);
        let at: Vec<_> = run.alerts.all.iter().map(|alert| alert.at).collect();
        assert_eq!(at, if count == first { vec![] } else { vec![begin] });
    }
}

#[test]
fn a_window_closes_without_waiting_for_the_prediction() {
    // Minutes of work; the bound is only not to be that.
    let long = CONSTRAINTS
        .replace("duration_s = 21600.0", "duration_s = 3e7")
        .replace("output_step_s = 60.0", "output_step_s = 600.0")
        .replace("100_000", "1_000_000_000");
    let live = Live::open(scenario(&long), null()).1;
    let mut window = window(Recording::live("live".to_owned(), &live));
    window.state_mut().follow(live);
    step_until(&mut window, "so far  |");
    let from = Instant::now();
    drop(window);
    let took = from.elapsed();
    assert!(took < Duration::from_secs(10), "{took:?}");
}
