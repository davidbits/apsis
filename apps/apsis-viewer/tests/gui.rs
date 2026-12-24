//! The interface through its own entries: the frame with keys and pointer, no window and no GPU, and the binary.

mod common;

use apsis_viewer::gui::{Aim, App};
use common::{LEO, recording, run_files};
use eframe::egui::{
    Event, Key, Modifiers, MouseWheelSource, MouseWheelUnit, PointerButton, Pos2, Rect, Role,
    TouchPhase, vec2,
};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT as _, Queryable as _};
use hifitime::Unit;
use std::path::Path;
use std::process::{Command, Output};

/// The interface on `leo-24h`, `at` seconds into it.
fn window(name: &str, at: f64) -> Harness<'static, App> {
    let run = recording(name);
    let start = run.span().0;
    let app = App::open(run, start + at * Unit::Second, Aim::default());
    let mut window = Harness::builder()
        .with_size(vec2(1600.0, 900.0))
        .build_ui_state(|ui, app: &mut App| app.frame(ui), app);
    window.run_steps(2);
    window
}

/// What the strip's field `name` shows.
fn field(window: &Harness<App>, name: &str) -> String {
    window.get_by_role_and_label(Role::TextInput, name).value().expect("a value")
}

fn press(window: &mut Harness<App>, modifiers: Modifiers, key: Key) {
    window.key_press_modifiers(modifiers, key);
    window.run_steps(2);
}

/// The viewport's caption, which tells where the camera is.
fn caption(window: &Harness<App>) -> String {
    let node = window.get_by_role(Role::Image);
    node.accesskit_node().label().expect("captioned")
}

fn timeline(window: &Harness<App>) -> Rect {
    window.get_by_role_and_label(Role::Slider, "timeline").rect()
}

fn button(window: &Harness<App>, pos: Pos2, button: PointerButton, pressed: bool) {
    window.event(Event::PointerButton { pos, button, pressed, modifiers: Modifiers::NONE });
}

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
    window.get_by_label("interpolated");
    for (key, shown, sample) in [
        (Key::Period, "12:51:00.000", "sample 51"),
        (Key::Period, "12:52:00.000", "sample 52"),
        (Key::Comma, "12:51:00.000", "sample 51"),
        (Key::Comma, "12:50:00.000", "sample 50"),
    ] {
        press(&mut window, Modifiers::NONE, key);
        assert_eq!(field(&window, "UTC"), format!("2025-06-01 {shown}"));
        window.get_by_label(sample);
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

/// Types `text` over the field `name`.
fn type_over(window: &mut Harness<App>, name: &str, text: &str) {
    window.get_by_role_and_label(Role::TextInput, name).click();
    window.run_steps(2);
    window.key_press_modifiers(Modifiers::COMMAND, Key::A);
    window.event(Event::Text(text.into()));
    window.run_steps(2);
    press(window, Modifiers::NONE, Key::Enter);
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
    command.arg("--picture").arg(picture).args(["--size", "640", "360"]).args(args);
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
    let near = ["--focus", "leo", "--distance", "2000", "--yaw", "-30", "--pitch", "20"];
    assert!(first != picture("c.png", &near));
}

#[test]
fn what_cannot_be_shown_ends_with_its_cause() {
    let out = run_files("gui_refused");
    let run = out.to_str().expect("text");
    let broken = out.with_file_name("broken.toml");
    std::fs::write(&broken, "schema = 2\n").expect("writes");
    let absent = out.with_file_name("absent.csv");
    let shown = [LEO, "--out", run];
    let cases: [(&[&str], &str); 9] = [
        (&["absent.toml", "--out", run], "cannot read the scenario absent.toml: "),
        (&[broken.to_str().expect("text"), "--out", run], "broken.toml: "),
        (&[LEO, "--out", absent.to_str().expect("text")], "absent.leo.csv: "),
        (&[LEO, "--out", "run.txt"], "must be .csv or .bin"),
        (&[LEO], "--out"),
        (
            &[&shown[..], &["--at", "86400.5"]].concat(),
            "--at 86400.5 is outside the run, which is from 0 to 86400 s",
        ),
        (&[&shown[..], &["--at", "-1"]].concat(), "--at -1 is outside the run"),
        (&[&shown[..], &["--at", "nan"]].concat(), "--at NaN is outside the run"),
        (&[&shown[..], &["--focus", "geo"]].concat(), "--focus geo: the run has only leo"),
    ];
    for (args, cause) in cases {
        let message = refused(&out, args);
        assert!(message.contains(cause), "{args:?}: {message}");
    }
    let track = out.with_file_name("leo.leo.csv");
    let text = std::fs::read_to_string(&track).expect("written");
    let half = text[..text.len() / 2].rfind('\n').expect("rows");
    std::fs::write(&track, &text[..=half]).expect("writes");
    let message = refused(&out, &shown);
    assert!(
        message.contains("leo.leo.csv: ") && message.contains("cut: it ends before"),
        "{message}"
    );
}
