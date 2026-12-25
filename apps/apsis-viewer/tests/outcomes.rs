//! What became of maneuvers and burns, and the engine's margins and power, through the interface: from a run's files,
//! from a session and from an older run.

mod common;
mod window;

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_io::record::{Output, Product};
use apsis_io::scenario::{ConstraintKind, Format, Scenario, parse};
use apsis_sim::constraint::margin;
use apsis_sim::subsystem::power;
use apsis_sim::world::{SpacecraftId, World, WorldState};
use apsis_viewer::events::{Kind, When};
use apsis_viewer::gui::{Aim, App, picture};
use apsis_viewer::quantity::Quantity;
use apsis_viewer::recording::Recording;
use apsis_viewer::source::Live;
use common::{older, product, recorded, write};
use eframe::egui::{Key, Modifiers, Role, Shape, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable as _;
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use std::fs::File;
use std::time::{Duration, Instant};
use window::{ask, click, field, press, showing, strip_says, timeline};

/// Six hours of leo: maneuvers applied, skipped in safe mode and skipped by a dead thruster, a burn flown and one cut
/// short; an energy and an altitude limit broken, and an eclipse limit met.
const OUTCOMES: &str = include_str!("data/leo-outcomes.toml");

/// What became of its maneuvers and burns, each lane in time order.
const BECAME: [&str; 5] = [
    "3.000 m/s RTN (applied)",
    "10.000 m/s RTN (skipped: mode safe has no thrust)",
    "1.000 m/s RTN (skipped: the thruster has failed)",
    "5.000 N RTN (burned for all of its 300.0 s)",
    "5.000 N RTN (burned 430.0 s of 900.0 s: the thruster failed)",
];

fn scenario() -> Scenario {
    parse(OUTCOMES, Format::Toml).expect("valid")
}

/// The finished prediction of a real session on [`OUTCOMES`].
fn predicted() -> Recording {
    let mut live = Live::open(scenario(), File::create("/dev/null").expect("opens")).1;
    let deadline = Instant::now() + Duration::from_secs(30);
    while !live.settled() {
        live.poll();
        assert!(Instant::now() < deadline, "no prediction");
        std::thread::yield_now();
    }
    let run = Recording::live("live".to_owned(), &live);
    live.close().expect("recorded");
    run
}

fn wide(window: &mut Harness<App>) {
    window.set_size(vec2(1920.0, 1080.0));
    window.run_steps(3);
}

/// The texts painted on the timeline.
fn painted(window: &Harness<App>) -> Vec<String> {
    let rect = timeline(window);
    let texts = window.output().shapes.iter().filter_map(|clipped| match &clipped.shape {
        Shape::Text(text) if rect.contains(text.pos) => Some(text.galley.text().to_owned()),
        _ => None,
    });
    texts.collect()
}

/// Steps `window` until its series are there; the bound only stops a hang.
fn evaluated(window: &mut Harness<App>) {
    let deadline = Instant::now() + Duration::from_secs(30);
    window.run_steps(2);
    while window.query_all_by_label_contains("being computed").next().is_some() {
        assert!(Instant::now() < deadline, "never evaluated");
        std::thread::sleep(Duration::from_millis(1));
        window.run_steps(1);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_run_and_a_session_show_what_was_applied_burned_and_skipped() {
    let finished = recorded(OUTCOMES, "outcomes_files");
    for (run, by) in [(finished, ""), (predicted(), "predicted: ")] {
        let became = BECAME.map(|text| text.replace('(', &format!("({by}")));
        let own = |e: &&apsis_viewer::events::Event| matches!(e.kind, Kind::Maneuver | Kind::Burn);
        let all: Vec<_> = run.events.all.iter().filter(own).cloned().collect();
        assert_eq!(all.iter().map(|e| e.what.clone()).collect::<Vec<_>>(), became);
        assert_eq!(
            all.iter().map(|e| e.done).collect::<Vec<_>>(),
            [true, false, false, true, true]
        );
        // From 04:40:00 to the failure at 04:47:10.
        let When::Between([Some(from), Some(to)]) = all[4].when else { panic!("{:?}", all[4]) };
        for (at, truth) in [(from, "2025-03-20T04:40:00 UTC"), (to, "2025-03-20T04:47:10 UTC")] {
            let truth: Epoch = truth.parse().expect("valid");
            assert!((at - truth).abs() < 1 * Unit::Microsecond, "{at}");
        }
        // What was applied steps the speed by as much, and what was skipped does not.
        for (k, step) in [(0, 3.0), (1, 0.0), (2, 0.0)] {
            let speed = |by: i64| run.at(all[k].at() + by * Unit::Millisecond)[0].velocity.norm();
            let stepped = speed(1) - speed(-1);
            assert!((stepped - step).abs() < 0.05, "{}: {stepped}", all[k].what);
        }

        let mut window = showing(run, 0.0);
        wide(&mut window);
        let texts = painted(&window);
        for text in [&became[0], &became[1], &became[3]] {
            assert!(texts.contains(text), "{text}: {texts:?}");
        }
        // The last of each lane may have no room beside it, but has in the strip.
        for (query, text) in [("maneuver leo 1.000", &became[2]), ("burn leo 430.0 s", &became[4])]
        {
            ask(&mut window, query);
            press(&mut window, Modifiers::NONE, Key::Enter);
            assert!(strip_says(&window, text), "{text}");
        }
        assert!(window.query_all_by_label_contains("older than").next().is_none());
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn an_older_run_says_what_is_not_computed_and_how_far_off_it_is_drawn() {
    let run = older(OUTCOMES, "outcomes_older");
    let mut window = showing(run, 0.0);
    wide(&mut window);
    // 10 m/s for an eighth of a minute, and five ninths of it.
    window.get_by_label_contains(
        "This run is older than its outcomes file: what became of its maneuvers",
    );
    window.get_by_label_contains("puts its spacecraft up to 75 m and 5.556 m/s off");
    window.get_by_label("maneuver (not computed) leo");
    window.get_by_label("burn (not computed) leo");
    let texts = painted(&window);
    let planned = "10.000 m/s RTN (planned: what became of it is not computed)";
    assert!(texts.iter().any(|text| text == planned), "{texts:?}");
    assert!(!texts.iter().any(|text| text.contains("applied") || text.contains("burned")));
    window.get_by_label("not computed: the run is older than its covariance file");
    // Its rows still have margins and power.
    for text in ["plot margin of reserve", "plot power into battery"] {
        window.state_mut().perform(text).expect("known");
    }
    evaluated(&mut window);
    for plot in ["plot of margin of reserve of leo", "plot of power into battery of leo"] {
        window.get_by_role_and_label(Role::Slider, plot);
    }
}

#[test]
fn an_older_run_whose_spacecraft_have_no_subsystems_is_drawn_as_flown() {
    let text = include_str!("../../../scenarios/leo-constraints.toml");
    let window = showing(older(text, "outcomes_exact"), 0.0);
    window.get_by_label_contains("its maneuvers are as flown, as no spacecraft with one has");
}

/// Asserts that `quantity` of leo has at the rows of `p`, after the first, the bits of `truth`, SI.
fn same_bits(run: &Recording, quantity: Quantity, truth: &[f64]) {
    let curve = quantity.curve(run, 0).expect("computed");
    let start = run.span().0;
    let mut rows = 0;
    for (k, value) in truth.iter().enumerate() {
        let x = (run.epoch(k) - start).to_seconds();
        let place = curve
            .x
            .iter()
            .position(|other| other.to_bits() == x.to_bits())
            .expect("a point at every row");
        let shown = value / quantity.unit(run).per;
        assert_eq!(curve.y[place].to_bits(), shown.to_bits(), "{quantity:?} at row {k}");
        rows += 1;
    }
    // Beside them only the least margin where the run located it.
    let more = usize::from(matches!(quantity, Quantity::Margin(_)));
    assert_eq!((rows, curve.x.len()), (run.states(), rows + more), "{quantity:?}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn the_series_are_the_engines_margin_power_and_covariance_at_the_rows_bit_for_bit() {
    let (s, leo) = (scenario(), SpacecraftId(0));
    let p = product(&s);
    let finished = recorded(OUTCOMES, "outcomes_series");
    for run in [finished, predicted()] {
        let rows = || p.tracks[0].iter();
        for (k, term) in s.physics.constraints.iter().enumerate().take(2) {
            let ConstraintKind::Band(level, least, most) = &term.kind else { panic!("a band") };
            let truth = rows().map(|row| {
                let world = WorldState { spacecraft: vec![*row] };
                margin(level, *least, *most, leo, &world).expect("has what it reads")
            });
            same_bits(&run, Quantity::Margin(k), &truth.collect::<Vec<_>>());
            // The least of all, which is between two rows.
            let curve = Quantity::Margin(k).curve(&run, 0).expect("computed");
            let least = curve.y.iter().copied().fold(f64::INFINITY, f64::min);
            let (truth, _) = p.least[k].expect("a margin");
            assert_eq!(least.to_bits(), (truth / Quantity::Margin(k).unit(&run).per).to_bits());
        }
        let power = |row| power(&s.plan, leo, &s.environment[0], row).expect("subsystems");
        let array: Vec<_> = rows().map(|row| power(row).array.expect("an array")).collect();
        same_bits(&run, Quantity::ArrayPower, &array);
        assert!(array.contains(&0.0) && array.iter().any(|x| *x > 400.0), "night and day");
        let battery: Vec<_> = rows().map(|row| power(row).battery.expect("a battery")).collect();
        same_bits(&run, Quantity::BatteryPower, &battery);
        let sigma = rows().map(|row| {
            let p = row.covariance.expect("has one").matrix();
            (p[(0, 0)] + p[(1, 1)] + p[(2, 2)]).sqrt()
        });
        same_bits(&run, Quantity::Sigma, &sigma.collect::<Vec<_>>());
        let why = Quantity::Margin(2).curve(&run, 0).err();
        let duration = "not computed: a limit on a duration has no margin at an instant";
        assert_eq!(why.as_deref(), Some(duration));
    }
}

/// [`scenario`] with leo's array fixed to its body.
fn fixed(s: &Scenario) -> World {
    let (mut config, mut state) = (s.plan.world.config().to_vec(), s.plan.world.state().clone());
    let inertia = MassProperties::new(Matrix3::identity() * 100.0, Matrix3::zeros());
    config[0].mass_properties = Some(inertia.expect("physical"));
    let array = config[0].subsystems.as_mut().and_then(|own| own.array.as_mut());
    array.expect("an array").normal_body = Some(Vector3::z());
    state.spacecraft[0].attitude = Some(turned(0));
    World::new(config.into(), state).expect("consistent")
}

/// Leo's attitude at row `k`, as no engine turned it.
fn turned(k: usize) -> Attitude {
    let orientation = UnitQuaternion::from_scaled_axis(Vector3::x() * (k as f64 * 0.1));
    Attitude { orientation, rate: Vector3::zeros() }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_body_fixed_arrays_power_follows_the_rows_attitude_and_is_not_computed_without_one() {
    let read = |s: Scenario, name: &str| {
        let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name).join("leo.csv");
        Recording::read(name.into(), s, &Output { path, binary: false }).expect("reads")
    };
    let mut s = scenario();
    let mut p: Product = product(&s);
    s.plan.world = fixed(&s);
    for (k, row) in p.tracks[0].iter_mut().enumerate() {
        row.attitude = Some(turned(k));
    }
    write(&s, &p, "outcomes_fixed");
    let truth = |row| power(&s.plan, SpacecraftId(0), &s.environment[0], row);
    let truth = p.tracks[0].iter().map(|row| truth(row).and_then(|p| p.array).expect("turned"));
    let truth: Vec<_> = truth.collect();
    let tracking = product(&scenario());
    assert_ne!(truth[60..70].to_vec(), vec![0.0; 10]);
    assert_eq!(tracking.tracks[0].len(), truth.len());
    let mut again = scenario();
    again.plan.world = fixed(&again);
    same_bits(&read(again, "outcomes_fixed"), Quantity::ArrayPower, &truth);

    // The files of a run before the array was fixed hold no attitude.
    let bare = scenario();
    let out = Output { path: write(&bare, &product(&bare), "outcomes_bare"), binary: false };
    common::make_older(&out);
    let mut later = scenario();
    later.plan.world = fixed(&later);
    let mut window = showing(read(later, "outcomes_bare"), 0.0);
    window.state_mut().perform("plot array power").expect("known");
    evaluated(&mut window);
    window.get_by_label(
        "array power: not computed: the files hold no attitude of leo, which its solar array turns with",
    );
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_margins_plot_has_the_cursor_and_says_which_row_its_value_is_of() {
    let run = recorded(OUTCOMES, "outcomes_cursor");
    let term = |k| Quantity::Margin(k);
    let (_, at) =
        run.board.rows.iter().find(|row| row.constraint == 0).and_then(|r| r.least).expect("one");
    let row = run.epoch(run.until(at) - 1);
    assert_eq!((term(0).valued(&run, at), term(1).valued(&run, at)), (at, row));
    let mut window = showing(run, 0.0);
    wide(&mut window);
    window.state_mut().perform("plot margin of reserve").expect("known");
    evaluated(&mut window);
    window.get_by_label("PLOT margin of reserve of leo, Wh");
    window.get_by_label("as recorded");
    // 150 Wh less the 60 Wh to keep.
    assert!(window.get_all_by_label("90.000 Wh").count() > 0);
    window.state_mut().perform("violation begins reserve").expect("known");
    window.run_steps(2);
    window.get_by_label("at the row before");
    // The board leads to where the run located the least.
    press(&mut window, Modifiers::NONE, Key::B);
    window.run_steps(3);
    let board = window.get_all_by_role(Role::Button);
    let least = board
        .filter(|node| format!("{node:?}").contains("reserve leo: VIOLATED"))
        .map(|node| node.rect().center())
        .next();
    click(&mut window, least.expect("on the board"));
    window.get_by_label("the least, as located");
    assert!(window.get_all_by_label("-32.561 Wh").count() > 0);
    // A press on the plot moves the one cursor.
    let plot =
        window.get_by_role_and_label(Role::Slider, "plot of margin of reserve of leo").rect();
    click(&mut window, plot.center());
    assert!(field(&window, "UTC").starts_with("2025-03-20 0"));
    let middle = field(&window, "UTC");
    assert!(middle.starts_with("2025-03-20 03:00:0") || middle.starts_with("2025-03-20 02:59:5"));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_mode_that_a_rule_sets_at_a_commands_epoch_holds_over_the_command() {
    // Half of the battery fails at 00:10, when it holds more: it is at 30 Wh, under `low`, and goes to `safe`.
    let at = "2025-03-20T00:10:00Z";
    let acts = format!(
        "commands = [{{ epoch_utc = \"{at}\", mode = \"nominal\" }}]\n\
         failures = [{{ epoch_utc = \"{at}\", battery_fraction = 0.2 }}, "
    );
    let text = OUTCOMES.replace("failures = [", &acts);
    let run = recorded(&text, "outcomes_tie");
    let tie = run.span().0 + 600 * Unit::Second;
    let truth = run.recorded(run.until(tie + 60 * Unit::Second) - 1, 0).subsystems.expect("has");
    assert_eq!(truth.mode, 1, "the run is in safe");
    let of = |kind| run.events.all.iter().filter(move |e| e.kind == kind);
    let level = of(Kind::Level).find(|e| e.what == "rule low, to mode safe").expect("fired");
    let command = of(Kind::Command).next().expect("commanded");
    assert_eq!(level.at(), command.at());
    let first = run.events.all.iter().find(|e| e.kind == Kind::Maneuver).expect("scheduled");
    assert_eq!(first.what, "3.000 m/s RTN (skipped: mode safe has no thrust)");
    let mut window = showing(run, 610.0);
    wide(&mut window);
    window.get_by_label("safe");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_picture_waits_for_its_series_and_is_the_same_twice() {
    let draw = || {
        let run = recorded(OUTCOMES, "outcomes_picture");
        let (at, aim) = (run.now, Aim { width: Some(1000.0), ..Aim::default() });
        let mut app = App::open(run, at, aim);
        for text in ["plot margin of reserve", "plot array power"] {
            app.perform(text).expect("known");
        }
        picture::render(&mut app, [1000, 700]).expect("drawn")
    };
    assert!(draw() == draw());
}
