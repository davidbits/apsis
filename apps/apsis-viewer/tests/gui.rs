//! The interface through its own entries: the frame with keys and pointer, no window and no GPU, and the binary.

mod common;
mod window;

use apsis_viewer::format;
use apsis_viewer::gui::App;
use common::{LEO, cost::cost, crowded, older, recorded, run_files};
use eframe::egui::epaint::ClippedShape;
use eframe::egui::{
    Event, Key, Modifiers, MouseWheelSource, MouseWheelUnit, PointerButton, Pos2, Role, Shape,
    TouchPhase, vec2,
};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT as _, Queryable as _};
use std::path::Path;
use std::process::{Command, Output};
use std::time::Duration;
use window::{
    ask, button, caption, field, press, showing, strip_says, timeline, type_over, window,
};

#[test]
fn space_plays_and_pauses() {
    let mut window = window("gui_space", 3000.0);
    assert_eq!(field(&window, "UTC"), "2025-06-01 12:50:00.000");
    window.get_by_label("paused");
    press(&mut window, Modifiers::NONE, Key::Space);
    window.run_steps(20);
    window.get_by_label("playing");
    let played = field(&window, "UTC");
    assert!(*"2025-06-01 12:50:00.000" < *played, "{played}");
    press(&mut window, Modifiers::NONE, Key::Space);
    let paused = field(&window, "UTC");
    window.run_steps(20);
    window.get_by_label("paused");
    assert_eq!(field(&window, "UTC"), paused);
}

#[test]
fn the_rate_keys_change_the_rate_shown_within_its_limits() {
    let mut window = window("gui_rate", 0.0);
    let shift = Modifiers::SHIFT;
    for (modifiers, key, shown) in [
        (Modifiers::NONE, Key::L, "10x"),
        (shift, Key::L, "20x"),
        (Modifiers::NONE, Key::J, "-20x"),
        (shift, Key::K, "-10x"),
        (Modifiers::NONE, Key::J, "10x"),
        (Modifiers::NONE, Key::K, "1x"),
    ] {
        press(&mut window, modifiers, key);
        assert_eq!(field(&window, "rate"), shown);
    }
    for (key, limit) in [(Key::L, "10000000x"), (Key::K, "0.1x")] {
        (0..10).for_each(|_| press(&mut window, Modifiers::NONE, key));
        assert_eq!(field(&window, "rate"), limit);
    }
}

#[test]
fn a_drag_on_the_timeline_moves_the_epoch_shown() {
    let mut window = window("gui_drag", 0.0);
    let bar = timeline(&window);
    window.hover_at(bar.left_center() + vec2(100.0, 0.0));
    window.drag_at(bar.left_center() + vec2(100.0, 0.0));
    window.hover_at(bar.center());
    window.run_steps(2);
    let middle = field(&window, "UTC");
    // Half of the run, to a tenth of a second: a point is over a minute.
    assert!(
        middle.starts_with("2025-06-02 00:00:00.0") || middle.starts_with("2025-06-01 23:59:59.9"),
        "{middle}"
    );
    window.hover_at(bar.right_center() + vec2(500.0, -300.0));
    window.run_steps(2);
    assert_eq!(field(&window, "UTC"), "2025-06-02 12:00:00.000");
    window.drop_at(bar.center());
    window.run_steps(2);
}

#[test]
fn the_step_keys_land_on_samples() {
    let mut window = window("gui_step", 3007.0);
    assert!(strip_says(&window, "interpolated"));
    for (key, shown, sample) in [
        (Key::Period, "12:51:00.000", "sample 51"),
        (Key::Period, "12:52:00.000", "sample 52"),
        (Key::Comma, "12:51:00.000", "sample 51"),
        (Key::Comma, "12:50:00.000", "sample 50"),
    ] {
        press(&mut window, Modifiers::NONE, key);
        assert_eq!(field(&window, "UTC"), format!("2025-06-01 {shown}"));
        assert!(strip_says(&window, sample));
    }
}

#[test]
fn at_each_end_time_waits_and_says_so() {
    let mut window = window("gui_ends", 86399.99);
    press(&mut window, Modifiers::NONE, Key::Period);
    press(&mut window, Modifiers::NONE, Key::Period);
    window.get_by_label("sample 1440");
    press(&mut window, Modifiers::NONE, Key::Space);
    window.get_by_label("waiting: end of the run");
    assert_eq!(field(&window, "UTC"), "2025-06-02 12:00:00.000");
}

#[test]
fn only_the_pointer_over_the_viewport_moves_the_camera() {
    let mut window = window("gui_pointer", 0.0);
    let (bar, still) = (timeline(&window).center(), caption(&window));
    let space = window.get_by_role(Role::Image).rect().center();
    let scroll = |window: &mut Harness<App>, at: Pos2| {
        window.hover_at(at);
        window.event(Event::MouseWheel {
            unit: MouseWheelUnit::Point,
            delta: vec2(0.0, 50.0),
            phase: TouchPhase::Move,
            source: MouseWheelSource::Wheel,
            modifiers: Modifiers::NONE,
        });
        window.run_steps(30);
    };
    let turn = |window: &mut Harness<App>, from: Pos2| {
        window.hover_at(from);
        button(window, from, PointerButton::Secondary, true);
        window.hover_at(from + vec2(40.0, -30.0));
        window.hover_at(space);
        button(window, space, PointerButton::Secondary, false);
        window.run_steps(2);
    };
    scroll(&mut window, bar);
    scroll(&mut window, Pos2::new(700.0, 10.0));
    turn(&mut window, bar);
    assert_eq!(caption(&window), still);

    scroll(&mut window, space);
    let nearer = caption(&window);
    assert_ne!(nearer, still);
    turn(&mut window, space + vec2(200.0, 100.0));
    assert_ne!(caption(&window), nearer);
}

#[test]
fn f_follows_the_craft_and_goes_back_to_the_body() {
    let mut window = window("gui_follow", 0.0);
    for name in ["leo", "Earth"] {
        press(&mut window, Modifiers::NONE, Key::F);
        assert!(caption(&window).starts_with(&format!("{name}  |")), "{}", caption(&window));
    }
}

#[test]
fn an_epoch_and_a_rate_can_be_typed_and_a_refusal_says_why() {
    let mut window = window("gui_type", 0.0);
    type_over(&mut window, "UTC", "2025-06-01 14:10:00");
    assert_eq!(field(&window, "UTC"), "2025-06-01 14:10:00.000");
    type_over(&mut window, "rate", "-500");
    assert_eq!(field(&window, "rate"), "-500x");
    for (name, text, why) in [
        ("UTC", "2026-01-01 00:00:00", "2026-01-01 00:00:00 is outside the run"),
        ("UTC", "noon", "'noon' is not an epoch such as 2025-06-01 14:10:00.000"),
        ("rate", "fast", "'fast' is not a rate such as 100x or -10x"),
    ] {
        type_over(&mut window, name, text);
        window.get_by_label(why);
    }
    assert_eq!(field(&window, "UTC"), "2025-06-01 14:10:00.000");
    assert_eq!(field(&window, "rate"), "-500x");
}

#[test]
fn keys_typed_into_a_field_are_no_commands() {
    let mut window = window("gui_typing", 0.0);
    window.get_by_role_and_label(Role::TextInput, "UTC").click();
    window.run_steps(2);
    for key in [Key::Space, Key::L, Key::Period] {
        press(&mut window, Modifiers::NONE, key);
    }
    window.get_by_label("paused");
    window.get_by_label("sample 0");
    assert_eq!(field(&window, "rate"), "1x");
}

/// Two spacecraft; a maneuver at 13:00, then one violation.
const CONSTRAINTS: &str = include_str!("../../../scenarios/leo-constraints.toml");

#[test]
fn the_event_keys_land_on_events_and_stop_at_the_ends_of_the_run() {
    let run = recorded(CONSTRAINTS, "gui_events");
    let text = std::fs::read_to_string(
        Path::new(env!("CARGO_TARGET_TMPDIR")).join("gui_events/leo.violations.csv"),
    );
    let text = text.expect("written");
    let row: Vec<_> = text.lines().nth(2).expect("one violation").split(',').collect();
    let of_file = |ns: &str| {
        let ns = ns.parse().expect("nanoseconds");
        format::utc(hifitime::Epoch::from_et_duration(
            hifitime::Duration::from_truncated_nanoseconds(ns),
        ))
    };
    let (begin, end) = (of_file(row[2]), of_file(row[3]));
    let mut window = showing(run, 0.0);
    // The strip names an event only at its very epoch.
    let maneuver = ("2025-06-01 13:00:00.000", "maneuver of chaser, 2.000 m/s RTN");
    let stops = [
        maneuver,
        (&begin, "violation of chaser begins, keepout"),
        (&end, "violation of chaser ends, keepout"),
        ("2025-06-01 18:00:00.000", "sample 360"),
        ("2025-06-01 18:00:00.000", "sample 360"),
    ];
    for (epoch, says) in stops {
        press(&mut window, Modifiers::NONE, Key::CloseBracket);
        assert_eq!(field(&window, "UTC"), epoch);
        assert!(strip_says(&window, says), "{says}");
    }
    for (epoch, says) in [stops[2], stops[1], maneuver, ("2025-06-01 12:00:00.000", "sample 0")] {
        press(&mut window, Modifiers::NONE, Key::OpenBracket);
        assert_eq!(field(&window, "UTC"), epoch);
        assert!(strip_says(&window, says), "{says}");
    }
}

#[test]
fn a_click_on_an_event_goes_to_its_very_epoch() {
    let mut window = showing(recorded(CONSTRAINTS, "gui_click"), 0.0);
    let bar = timeline(&window);
    // The maneuver's lane is the first; an hour of six, two points off.
    let at = bar.left_top() + vec2(bar.width() / 6.0 + 2.0, 9.0);
    window.hover_at(at);
    window.drag_at(at);
    window.drop_at(at);
    window.run_steps(2);
    assert_eq!(field(&window, "UTC"), "2025-06-01 13:00:00.000");
    window.get_by_label_contains("maneuver of chaser");
}

#[test]
fn zoom_and_pan_of_the_timeline_keep_the_epoch() {
    let mut window = window("gui_zoom", 3000.0);
    let shows =
        |window: &Harness<App>| window.get_by_label_contains("shows ").value().expect("text");
    assert_eq!(shows(&window), "shows 1d 00:00:00.000, the whole run");
    let bar = timeline(&window);
    let wheel = |window: &mut Harness<App>, delta| {
        window.hover_at(bar.center());
        window.event(Event::MouseWheel {
            unit: MouseWheelUnit::Point,
            delta,
            phase: TouchPhase::Move,
            source: MouseWheelSource::Wheel,
            modifiers: Modifiers::NONE,
        });
        window.run_steps(30);
    };
    let kept = |window: &Harness<App>| {
        assert_eq!(field(window, "UTC"), "2025-06-01 12:50:00.000");
        window.get_by_label("sample 50");
    };
    wheel(&mut window, vec2(0.0, 300.0));
    let nearer = shows(&window);
    assert!(nearer.starts_with("shows 0d 07:"), "{nearer}");
    kept(&window);
    // Dragged with the middle button until the run's start is at the left.
    button(&window, bar.center(), PointerButton::Middle, true);
    window.hover_at(bar.center() + vec2(200.0, 0.0));
    window.hover_at(bar.center() + vec2(3000.0, 0.0));
    button(&window, bar.center(), PointerButton::Middle, false);
    window.run_steps(2);
    kept(&window);
    window.hover_at(bar.left_center());
    window.drag_at(bar.left_center());
    window.drop_at(bar.left_center());
    window.run_steps(2);
    assert_eq!(field(&window, "UTC"), "2025-06-01 12:00:00.000");
    type_over(&mut window, "UTC", "2025-06-01 12:49:30");
    press(&mut window, Modifiers::NONE, Key::Period);
    press(&mut window, Modifiers::NONE, Key::ArrowRight);
    press(&mut window, Modifiers::NONE, Key::Minus);
    kept(&window);
    // Down to a second about the cursor.
    (0..30).for_each(|_| press(&mut window, Modifiers::NONE, Key::Plus));
    assert_eq!(shows(&window), "shows 0d 00:00:01.000");
    kept(&window);
    press(&mut window, Modifiers::NONE, Key::Num0);
    assert_eq!(shows(&window), "shows 1d 00:00:00.000, the whole run");
    kept(&window);
}

#[test]
fn lanes_without_room_are_reached_by_the_wheel_over_their_names() {
    let mut window = showing(recorded(CONSTRAINTS, "gui_lanes"), 0.0);
    window.set_size(vec2(1100.0, 400.0));
    window.run_steps(3);
    let last = "violation keepout chaser";
    assert!(window.query_by_label(last).is_none());
    window.get_by_label("maneuver chaser").hover();
    window.event(Event::MouseWheel {
        unit: MouseWheelUnit::Point,
        delta: vec2(0.0, -400.0),
        phase: TouchPhase::Move,
        source: MouseWheelSource::Wheel,
        modifiers: Modifiers::NONE,
    });
    window.run_steps(30);
    window.get_by_label(last);
    assert!(window.query_by_label("maneuver chaser").is_none());
}

#[test]
fn a_lane_of_an_older_run_says_what_is_not_computed_in_a_narrow_window_however_long_its_name() {
    let craft = "a_spacecraft_with_a_name_that_no_lane_has_room_for";
    let burn = "burns = [{ start_utc = \"2025-06-01T14:00:00Z\", duration_s = 600.0, axes = \"rtn\", \
                thrust_n = [0.0, 5.0, 0.0], isp_s = 300.0 }]\nmaneuvers = ";
    let text = CONSTRAINTS.replace("chaser", craft).replace("maneuvers = ", burn);
    let mut window = showing(older(&text, "gui_older"), 0.0);
    window.set_size(vec2(1000.0, 700.0));
    window.run_steps(3);
    let names = timeline(&window).min.x;
    // What is painted, not the text before it is cut.
    let painted = |shape: &ClippedShape| match &shape.shape {
        Shape::Text(text) if text.pos.x < names => {
            let glyphs = text.galley.rows.iter().flat_map(|row| &row.glyphs);
            Some(glyphs.map(|glyph| glyph.chr).collect::<String>())
        }
        _ => None,
    };
    let painted: Vec<_> = window.output().shapes.iter().filter_map(painted).collect();
    for name in ["maneuver (not computed) a_", "burn (not computed) a_"] {
        let lane = painted.iter().find(|text| text.starts_with(name));
        assert!(lane.is_some_and(|lane| lane.ends_with('\u{2026}')), "{name}: {painted:?}");
    }
}

#[test]
fn a_kind_the_files_do_not_hold_reads_not_computed() {
    let mut window = window("gui_absent", 0.0);
    // Room for every lane.
    window.set_size(vec2(1600.0, 2000.0));
    window.run_steps(3);
    for why in [
        "the scenario has no eclipse detector",
        "the scenario has no access detector",
        "the scenario has no line_of_sight detector",
        "the scenario has no constraints",
    ] {
        window.get_by_label(&format!("not computed: {why}"));
    }
    let subsystems = "not computed: no spacecraft has subsystems";
    assert_eq!(window.get_all_by_label(subsystems).count(), 2);
}

#[test]
fn the_palette_goes_to_an_event_and_to_a_craft_by_name() {
    let mut window = showing(recorded(CONSTRAINTS, "gui_palette"), 0.0);
    ask(&mut window, "Chaser man");
    press(&mut window, Modifiers::NONE, Key::Enter);
    assert_eq!(field(&window, "UTC"), "2025-06-01 13:00:00.000");
    window.get_by_label_contains("maneuver of chaser");
    assert!(window.query_by_label("COMMANDS").is_none());

    ask(&mut window, "chaser");
    window.get_by_label_contains("select and look at").click();
    window.run_steps(2);
    assert!(caption(&window).starts_with("chaser  |"), "{}", caption(&window));
    assert_eq!(field(&window, "UTC"), "2025-06-01 13:00:00.000");
}

#[test]
fn the_palette_lists_commands_with_their_keys_and_does_the_one_chosen() {
    let mut window = window("gui_commands", 0.0);
    ask(&mut window, "2x rate");
    for (name, key) in [("Rate 2x faster", "Shift+L"), ("Rate 2x slower", "Shift+K")] {
        let row = window.get_by_label_contains(name).accesskit_node().label().expect("text");
        assert!(row.contains(key), "{row}");
    }
    // The letters typed are no commands, and Down goes from faster to slower.
    window.get_by_label("paused");
    press(&mut window, Modifiers::NONE, Key::ArrowDown);
    press(&mut window, Modifiers::NONE, Key::Enter);
    assert_eq!(field(&window, "rate"), "0.5x");
    ask(&mut window, "");
    press(&mut window, Modifiers::NONE, Key::Escape);
    assert!(window.query_by_label("COMMANDS").is_none());
    for (text, at, rate) in [
        ("play", "", ""),
        ("rate 1e4", "", "10000x"),
        ("goto 2025-06-01 14:10", "2025-06-01 14:10:00.000", "10000x"),
    ] {
        ask(&mut window, text);
        press(&mut window, Modifiers::NONE, Key::Enter);
        if !at.is_empty() {
            assert_eq!(field(&window, "UTC"), at);
        }
        if !rate.is_empty() {
            assert_eq!(field(&window, "rate"), rate);
        }
    }
    // To go somewhere is to stay there.
    window.get_by_label("paused");
    press(&mut window, Modifiers::NONE, Key::G);
    window.event(Event::Text("2026-01-01 00:00".into()));
    window.run_steps(2);
    window.get_by_label("2026-01-01 00:00 is outside the run");
}

#[test]
fn a_frame_of_a_crowded_run_with_the_palette_open_is_laid_out_in_time() {
    // At 60 Hz; the best of twenty in CPU time of this thread, which lays all of it out.
    const FRAME: Duration = Duration::from_micros(16_667);
    let mut window = showing(crowded("gui_crowded"), 40_000.0);
    ask(&mut window, "leo ecl");
    let took = (0..20).map(|_| {
        window.event(Event::Text(" ".into()));
        cost(|| window.step())
    });
    let best = took.min().expect("twenty");
    println!("a frame in {best:?}");
    assert!(best < FRAME, "{best:?}");
}

#[test]
fn the_strip_is_one_line_however_narrow_the_window() {
    let run = recorded(CONSTRAINTS, "gui_narrow");
    let mut window = showing(run, 3600.0);
    press(&mut window, Modifiers::NONE, Key::CloseBracket);
    let top = window.get_by_role(Role::Image).rect().min.y;
    window.set_size(vec2(1100.0, 700.0));
    window.run_steps(3);
    // The narrow layout is the workspace's own, not a change to it.
    window.get_by_label("Flight");
    assert_eq!(window.get_by_role(Role::Image).rect().min.y, top);
}

#[test]
fn with_no_run_the_three_regions_say_so() {
    let mut window =
        Harness::builder().build_ui_state(|ui, app: &mut App| app.frame(ui), App::new());
    window.run_steps(2);
    for region in ["no epoch or rate", "no time span", "nothing to draw"] {
        window.get_by_label(&format!("no run loaded: {region}"));
    }
}

/// The binary, always with `--picture`, so that no window can open.
fn viewer(picture: &Path, args: &[&str]) -> Output {
    let mut command = Command::new(env!("CARGO_BIN_EXE_apsis-viewer"));
    command.arg("--picture").arg(picture).args(args);
    if !args.contains(&"--size") {
        command.args(["--size", "640", "360"]);
    }
    command.output().expect("starts")
}

/// The message of a run of the binary that must fail and write no picture.
fn refused(out: &Path, args: &[&str]) -> String {
    let picture = out.with_file_name("refused.png");
    let output = viewer(&picture, args);
    assert!(!output.status.success() && !picture.exists(), "{args:?}");
    String::from_utf8(output.stderr).expect("text")
}

#[test]
fn the_same_arguments_give_the_same_picture_and_another_camera_another() {
    let out = run_files("gui_picture");
    let run = out.to_str().expect("text");
    let picture = |name: &str, extra: &[&str]| {
        let file = out.with_file_name(name);
        let output = viewer(&file, &[&[LEO, "--out", run, "--at", "3000"], extra].concat());
        assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
        std::fs::read(file).expect("written")
    };
    let first = picture("a.png", &[]);
    assert!(first == picture("b.png", &[]));
    // Closed and opened, a panel leaves the layout it had.
    let wide = ["--size", "1600", "900"];
    let closed = ["--do", "show or hide the inspector"];
    let flight = picture("f.png", &wide);
    assert!(flight != picture("g.png", &[&wide[..], &closed].concat()));
    assert!(flight == picture("h.png", &[&wide[..], &closed, &closed].concat()));
    assert!(flight != picture("i.png", &[&wide[..], &["--do", "workspace plots"]].concat()));
    let near = ["--focus", "leo", "--distance", "2000", "--yaw", "-30", "--pitch", "20"];
    assert!(first != picture("c.png", &near));
    let asked = ["--event", "maneuver", "--timeline", "600", "--palette", "next"];
    let open = picture("d.png", &asked);
    assert!(open == picture("e.png", &asked) && open != first);
}

#[test]
fn the_same_estimates_and_parts_give_the_same_picture_of_a_session() {
    const DIR: &str = env!("CARGO_MANIFEST_DIR");
    let scenario = format!("{DIR}/../../scenarios/leo-constraints.toml");
    let estimates = format!("{DIR}/tests/data/leo-constraints.jsonl");
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("gui_session");
    std::fs::create_dir_all(&dir).expect("creates");
    let picture = |name: &str, extra: &[&str]| {
        let file = dir.join(name);
        let output = viewer(&file, &[&[scenario.as_str()], extra].concat());
        assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
        std::fs::read(file).expect("written")
    };
    let part = ["--estimates", &estimates, "--parts", "40"];
    let first = picture("a.png", &part);
    assert!(first == picture("b.png", &part));
    assert!(first != picture("c.png", &part[..2]) && first != picture("d.png", &part[2..]));
}

#[test]
fn what_cannot_be_shown_ends_with_its_cause() {
    let out = run_files("gui_refused");
    let run = out.to_str().expect("text");
    let broken = out.with_file_name("broken.toml");
    std::fs::write(&broken, "schema = 2\n").expect("writes");
    let absent = out.with_file_name("absent.csv");
    let shown = [LEO, "--out", run];
    let cases: [(&[&str], &str); 15] = [
        (&["absent.toml", "--out", run], "cannot read the scenario absent.toml: "),
        (&[broken.to_str().expect("text"), "--out", run], "broken.toml: "),
        (&[LEO, "--out", absent.to_str().expect("text")], "absent.leo.csv: "),
        (&[LEO, "--out", "run.txt"], "must be .csv or .bin"),
        (&[LEO, "--estimates", "absent.jsonl"], "cannot read the estimates absent.jsonl: "),
        (&[LEO, "--estimates", LEO], "line 1 of the estimates "),
        (&[LEO, "--record", LEO], "cannot make the record "),
        (&[LEO, "--out", run, "--parts", "1"], "--parts"),
        (
            &[&shown[..], &["--at", "86400.5"]].concat(),
            "--at 86400.5 is outside the run, which is from 0 to 86400 s",
        ),
        (&[&shown[..], &["--at", "-1"]].concat(), "--at -1 is outside the run"),
        (&[&shown[..], &["--at", "nan"]].concat(), "--at NaN is outside the run"),
        (
            &[&shown[..], &["--event", "eclipse"]].concat(),
            "--event eclipse: no such event from then on",
        ),
        (
            &[&shown[..], &["--workspaces", broken.to_str().expect("text")]].concat(),
            "cannot read the workspaces ",
        ),
        (&[&shown[..], &["--do", "fly home"]].concat(), "--do fly home: "),
        (&[&shown[..], &["--focus", "geo"]].concat(), "--focus geo: the run has only leo"),
    ];
    for (args, cause) in cases {
        let message = refused(&out, args);
        assert!(message.contains(cause), "{args:?}: {message}");
    }
    let track = out.with_file_name("leo.leo.csv");
    let text = std::fs::read_to_string(&track).expect("written");
    let first = text.match_indices('\n').nth(2).expect("rows").0;
    std::fs::write(&track, &text[..=first]).expect("writes");
    let message = refused(&out, &shown);
    let cause = "leo.leo.csv: a run has at least two states, and this file holds 1";
    assert!(message.contains(cause), "{message}");
    std::fs::write(&track, &text).expect("writes");
    let edited = out.with_file_name("edited.toml");
    let scenario = std::fs::read_to_string(LEO).expect("reads");
    let later = scenario.replace("propellant_mass_kg = 0.0", "propellant_mass_kg = 1.0");
    assert_ne!(later, scenario);
    std::fs::write(&edited, later).expect("writes");
    let message = refused(&out, &[edited.to_str().expect("text"), "--out", run]);
    let cause = "leo.leo.csv: not a run of this scenario: the propellant of its first row is not";
    assert!(message.contains(cause), "{message}");
    let half = text[..text.len() / 2].rfind('\n').expect("rows");
    std::fs::write(&track, &text[..=half]).expect("writes");
    let message = refused(&out, &shown);
    assert!(
        message.contains("leo.leo.csv: ") && message.contains("cut: it ends before"),
        "{message}"
    );
}
