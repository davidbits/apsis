//! The panels through the interface's own entries: the one selection, the tree, the inspector, the plots and the
//! workspaces (ADR 0059 items 1, 5 and 8).

mod common;
mod window;

use apsis_viewer::gui::App;
use common::{cost::cost, edited_later, equipped, stations};
use eframe::egui::{
    Event, Key, Modifiers, OutputCommand, PointerButton, Pos2, Rect, Role, Shape,
    accesskit::Toggled, vec2,
};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT as _, Queryable as _};
use std::fs::Permissions;
use std::os::unix::fs::PermissionsExt as _;
use std::path::{Path, PathBuf};
use std::time::Duration;
use window::{ask, button, caption, click, field, press, showing, strip_says, timeline, type_over};

/// Where the button that starts with `name` is, and whether it is on, in the tree or among the timeline's lanes.
fn row(window: &Harness<App>, name: &str) -> (Rect, bool) {
    let row = window
        .get_all_by_role(Role::Button)
        .find(|n| n.accesskit_node().label().is_some_and(|l| l.starts_with(name)))
        .unwrap_or_else(|| panic!("no row {name}"));
    (row.rect(), row.accesskit_node().toggled() == Some(Toggled::True))
}

/// Asserts that the tree, the scene, the inspector, the palette and, by `lane`, the timeline have `name` selected.
fn selected(window: &mut Harness<App>, name: &str, kind: &str, lane: Option<&str>) {
    assert!(row(window, &format!("{name} {kind}")).1, "the tree");
    assert!(caption(window).contains(&format!("|  selected: {name}  |")), "{}", caption(window));
    let titled = |node: &Rect| node.min.x > 1200.0 && node.max.y < 80.0;
    assert!(window.get_all_by_label(name).any(|n| titled(&n.rect())), "the inspector");
    for other in ["derived maneuver chaser", "contact turin leo", "violation keepout chaser"] {
        assert_eq!(
            row(window, other).1,
            lane == Some(other) || lane == Some("chaser") && other.ends_with("chaser")
        );
    }
    ask(window, "");
    window.get_by_label(&format!("selected: {name}"));
    press(window, Modifiers::NONE, Key::Escape);
}

#[test]
fn a_selection_made_in_any_one_place_shows_in_the_others() {
    let mut window = showing(equipped("panels_select"), 0.0);
    // Room for every lane.
    window.set_size(vec2(1600.0, 2000.0));
    window.run_steps(3);
    selected(&mut window, "leo", "spacecraft", Some("contact turin leo"));
    // In the tree.
    let chaser = row(&window, "chaser spacecraft").0.center();
    click(&mut window, chaser);
    selected(&mut window, "chaser", "spacecraft", Some("chaser"));
    // In the scene: the body, and leo, once it is what is looked at.
    let middle = window.get_by_role(Role::Image).rect().center();
    window.get_by_label("Look at").click();
    window.run_steps(2);
    let body = row(&window, "Earth central body").0.center();
    click(&mut window, body);
    selected(&mut window, "Earth", "central body", None);
    click(&mut window, middle);
    selected(&mut window, "chaser", "spacecraft", Some("chaser"));
    // On the timeline: turin loses leo at 1000 s of six hours, in the lane of its contacts.
    let bar = timeline(&window);
    let lane = row(&window, "contact turin leo").0.center().y;
    click(&mut window, Pos2::new(bar.min.x + bar.width() * 1000.0 / 21_600.0, lane));
    assert_eq!(field(&window, "UTC"), "2025-06-01 12:16:40.000");
    selected(&mut window, "leo", "spacecraft", Some("contact turin leo"));
    // In the palette.
    ask(&mut window, "turin station");
    press(&mut window, Modifiers::NONE, Key::Escape);
    ask(&mut window, "turin");
    press(&mut window, Modifiers::NONE, Key::Enter);
    selected(&mut window, "turin", "station", Some("contact turin leo"));
}

#[test]
fn a_filter_typed_over_ten_thousand_rows_is_answered_in_a_frame() {
    // At 60 Hz; the best of twenty in CPU time of this thread, which lays all of it out.
    const FRAME: Duration = Duration::from_micros(16_667);
    let mut window = showing(stations("panels_filter"), 0.0);
    window.get_by_role_and_label(Role::TextInput, "Filter").click();
    window.run_steps(2);
    let took = (0..20).map(|k| {
        window.event(Event::Text(if k == 0 { "station 77" } else { "7" }.into()));
        if k > 0 {
            window.event(Event::Key {
                key: Key::Backspace,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: Modifiers::NONE,
            });
        }
        cost(|| window.step())
    });
    let best = took.min().expect("twenty");
    println!("a filter over 1e4 rows in {best:?}");
    assert!(best < FRAME, "{best:?}");
    row(&window, "station 77 station");
    row(&window, "Earth central body");
    assert_eq!(field(&window, "Filter"), "station 77");
    window.event(Event::Text(" none".into()));
    window.run_steps(2);
    window.get_by_label("nothing in this run is called 'station 77 none'");
}

/// What the last frame put on the clipboard.
fn copied(window: &Harness<App>) -> String {
    let commands = &window.output().platform_output.commands;
    let mut text = commands.iter().filter_map(|c| match c {
        OutputCommand::CopyText(text) => Some(text.clone()),
        _ => None,
    });
    text.next_back().expect("copied")
}

#[test]
fn a_field_copies_its_exact_value_and_unit_and_refuses_to_be_typed_over() {
    let run = equipped("panels_copy");
    let at = run.span().0 + 1234.5 * hifitime::Unit::Second;
    let leo = &run.at(at)[0];
    let (z, speed) = (leo.position.z, leo.velocity.norm());
    let mut window = showing(run, 1234.5);
    assert_eq!(field(&window, "position z"), format!("{:.3}", z / 1000.0));
    let line = window.get_by_role_and_label(Role::TextInput, "position z").rect().center().y;
    let copy = window.get_all_by_label("copy").find(|n| (n.rect().center().y - line).abs() < 3.0);
    let copy = copy.expect("a button").rect().center();
    window.hover_at(copy);
    window.drag_at(copy);
    window.step();
    button(&window, copy, PointerButton::Primary, false);
    window.step();
    assert_eq!(copied(&window), format!("{z:?} m"));

    window.get_by_role_and_label(Role::TextInput, "speed").click();
    window.run_steps(2);
    window.event(Event::Copy);
    window.step();
    assert_eq!(copied(&window), format!("{speed:?} m/s"));

    window.event(Event::Text("9".into()));
    window.run_steps(2);
    assert_eq!(field(&window, "speed"), format!("{speed:.3}"));
    let why =
        "recorded: a change is a draft, a branch the engine computes, and a finished run has none";
    let told = |window: &Harness<App>| window.query_all_by_label(why).count();
    let scrolled = told(&window);
    assert!(scrolled >= 1);
    press(&mut window, Modifiers::NONE, Key::Escape);
    window.run_steps(2);
    assert_eq!(told(&window), scrolled - 1);
}

#[test]
fn what_is_derived_from_the_plan_says_so_in_the_strip_and_the_inspector() {
    let mut window = showing(equipped("panels_derived"), 0.0);
    ask(&mut window, "maneuver chaser");
    window.get_by_label_contains("(flown: derived from the plan)");
    press(&mut window, Modifiers::NONE, Key::Enter);
    let says = "maneuver of chaser, 2.000 m/s RTN (flown: derived from the plan)";
    assert!(strip_says(&window, says));
    // Its own section is under the others.
    window.set_size(vec2(1600.0, 2400.0));
    window.run_steps(3);
    window.get_by_label("T+0d 01:00:00.000 maneuver, 2.000 m/s RTN (flown: derived from the plan)");
}

/// The texts painted in the scene.
fn scene(window: &Harness<App>) -> Vec<String> {
    let rect = window.get_by_role(Role::Image).rect();
    let shapes = window.output().shapes.iter().filter_map(|s| match &s.shape {
        Shape::Text(text) if rect.contains(text.pos) => Some(text.galley.text().to_owned()),
        _ => None,
    });
    shapes.collect()
}

#[test]
fn the_scene_marks_only_events_in_the_timelines_window_and_a_lane_counts_the_others() {
    let mut window = showing(equipped("panels_marks"), 3000.0);
    // Room for every lane.
    window.set_size(vec2(1600.0, 2000.0));
    window.run_steps(3);
    // But for the legend.
    let event =
        |t: &&String| t.contains(" of ") && !t.starts_with("vectors ") && !t.starts_with("lines ");
    let named = |window: &Harness<App>| scene(window).iter().filter(event).count();
    assert!(named(&window) > 0, "{:?}", scene(&window));
    // Between two events, down to a window that has neither.
    type_over(&mut window, "UTC", "2025-06-01 12:55:00");
    (0..30).for_each(|_| press(&mut window, Modifiers::NONE, Key::Plus));
    window.get_by_label("shows 0d 00:00:01.000");
    assert_eq!(named(&window), 0, "{:?}", scene(&window));
    assert_eq!(window.get_all_by_label("none here: 0 before, 1 after").count(), 2);
}

/// Where the panels are, by their tabs.
fn tabs(window: &Harness<App>) -> Vec<(String, Rect)> {
    let all = ["OBJECTS", "SCENE", "INSPECTOR", "TIMELINE", "PLOT"];
    all.iter()
        .flat_map(|name| window.query_all_by_label_contains(name))
        .map(|n| (n.accesskit_node().label().unwrap_or_default(), n.rect()))
        .collect()
}

#[test]
fn a_workspace_comes_back_as_it_was_after_its_panels_are_closed() {
    let mut window = showing(equipped("panels_workspace"), 0.0);
    window.get_by_label("Workspace: Flight");
    let (first, scene) = (tabs(&window), window.get_by_role(Role::Image).rect());
    press(&mut window, Modifiers::NONE, Key::I);
    press(&mut window, Modifiers::NONE, Key::O);
    window.get_by_label("Workspace: Flight, changed");
    assert!(window.query_by_label("INSPECTOR").is_none());
    assert!(window.get_by_role(Role::Image).rect().width() > scene.width());
    // Each to its own place.
    press(&mut window, Modifiers::NONE, Key::O);
    press(&mut window, Modifiers::NONE, Key::I);
    window.get_by_label("Workspace: Flight");
    assert_eq!((tabs(&window), window.get_by_role(Role::Image).rect()), (first.clone(), scene));

    ask(&mut window, "plot speed");
    press(&mut window, Modifiers::NONE, Key::Enter);
    let own = tabs(&window);
    assert_ne!(own, first);
    ask(&mut window, "save workspace mine");
    press(&mut window, Modifiers::NONE, Key::Enter);
    window.get_by_label("Workspace: mine");
    for (name, layout) in [("flight", &first), ("mine", &own)] {
        ask(&mut window, &format!("workspace {name}"));
        press(&mut window, Modifiers::NONE, Key::Enter);
        window.run_steps(2);
        assert_eq!(tabs(&window), *layout, "{name}");
    }
    ask(&mut window, "save workspace Plots");
    press(&mut window, Modifiers::NONE, Key::Enter);
    window.get_by_label("Plots comes with the viewer: save under another name");
}

#[test]
fn plots_share_the_cursor_and_follow_the_timelines_window() {
    let mut window = showing(equipped("panels_plots"), 3000.0);
    ask(&mut window, "workspace plots");
    press(&mut window, Modifiers::NONE, Key::Enter);
    window.run_steps(2);
    let plot = |window: &Harness<App>, of: &str| {
        window.get_by_role_and_label(Role::Slider, &format!("plot of {of} of leo")).rect()
    };
    let (altitude, battery) = (plot(&window, "altitude"), plot(&window, "battery level"));
    let bar = timeline(&window);
    for rect in [altitude, battery] {
        assert_eq!((rect.min.x, rect.max.x), (bar.min.x, bar.max.x));
    }
    // The middle of the six hours, by a click on a plot.
    click(&mut window, battery.center());
    assert!(field(&window, "UTC").starts_with("2025-06-01 1"), "{}", field(&window, "UTC"));
    let middle = field(&window, "UTC");
    assert!(middle.starts_with("2025-06-01 15:00:0") || middle.starts_with("2025-06-01 14:59:5"));
    // A follower zooms the timeline.
    window.hover_at(altitude.center());
    window.event(Event::MouseWheel {
        unit: eframe::egui::MouseWheelUnit::Point,
        delta: vec2(0.0, 300.0),
        phase: eframe::egui::TouchPhase::Move,
        source: eframe::egui::MouseWheelSource::Wheel,
        modifiers: Modifiers::NONE,
    });
    window.run_steps(30);
    let shows = window.get_by_label_contains("shows ").value().expect("text");
    assert!(shows.starts_with("shows 0d 01:"), "{shows}");
    assert_eq!(field(&window, "UTC"), middle);
}

#[test]
fn named_workspaces_are_kept_in_their_file_and_a_bad_file_is_left_as_it_is() {
    let file = Path::new(env!("CARGO_TARGET_TMPDIR")).join("panels_kept/workspaces.json");
    // Of the run of this test before.
    let _absent = std::fs::remove_file(&file);
    let mut window = showing(equipped("panels_kept"), 0.0);
    window.state_mut().keep(file.clone()).expect("nothing there yet");
    for text in ["plot speed", "show or hide the objects", "save workspace mine"] {
        window.state_mut().perform(text).expect("done");
    }
    window.run_steps(2);
    let own = tabs(&window);
    let mut window = showing(equipped("panels_kept"), 0.0);
    window.state_mut().keep(file.clone()).expect("reads");
    window.state_mut().perform("workspace mine").expect("known");
    window.run_steps(2);
    assert_eq!(tabs(&window), own);

    std::fs::write(&file, "[{").expect("writes");
    let mut window = showing(equipped("panels_kept"), 0.0);
    let error = window.state_mut().keep(file.clone()).expect_err("refused");
    assert!(error.starts_with("cannot read the workspaces "), "{error}");
    let error = window.state_mut().perform("save workspace mine").expect_err("not kept");
    assert!(error.starts_with("the workspaces are not kept: cannot read "), "{error}");
    assert_eq!(std::fs::read_to_string(&file).expect("there"), "[{");
}

/// An empty directory of the test's own.
fn directory(name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    // Of the run of this test before.
    let _absent = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("creates");
    dir
}

#[test]
fn a_default_file_that_cannot_be_read_is_told_in_the_strip_and_left_as_it_is() {
    let file = directory("panels_default").join("workspaces.json");
    std::fs::write(&file, "[{").expect("writes");
    let mut window = showing(equipped("panels_default_run"), 0.0);
    window.state_mut().keep_default(file.clone());
    window.run_steps(2);
    assert!(strip_says(&window, "cannot read the workspaces "));
    window.get_by_label("Workspace: Flight");
    // What is done next is not refused for it, and does not hide it.
    window.state_mut().perform("workspace plots").expect("comes with the viewer");
    window.run_steps(2);
    window.get_by_label("Workspace: Plots");
    assert!(strip_says(&window, "cannot read the workspaces "));
    ask(&mut window, "save workspace mine");
    press(&mut window, Modifiers::NONE, Key::Enter);
    assert!(strip_says(&window, "the workspaces are not kept: cannot read "));
    assert_eq!(std::fs::read_to_string(&file).expect("there"), "[{");
}

#[test]
fn a_save_replaces_the_file_whole_and_one_that_fails_leaves_it() {
    let dir = directory("panels_replaced");
    let (file, before) = (dir.join("workspaces.json"), dir.join("before.json"));
    let mut window = showing(equipped("panels_replaced_run"), 0.0);
    window.state_mut().keep(file.clone()).expect("nothing there yet");
    window.state_mut().perform("save workspace first").expect("kept");
    let first = std::fs::read(&file).expect("there");
    // Another name of the same file: a write in place would show in it.
    std::fs::hard_link(&file, &before).expect("links");
    window.state_mut().perform("save workspace second").expect("kept");
    assert_eq!(std::fs::read(&before).expect("there"), first);
    let second = std::fs::read(&file).expect("there");
    assert_ne!(second, first);
    assert_eq!(std::fs::read_dir(&dir).expect("lists").count(), 2);

    // No new file can be made here, though the old one could be written over.
    let mode = |mode| std::fs::set_permissions(&dir, Permissions::from_mode(mode)).expect("owned");
    mode(0o555);
    let error = window.state_mut().perform("save workspace third").expect_err("unwritable");
    mode(0o755);
    assert!(error.starts_with("the workspaces are not kept in "), "{error}");
    assert_eq!(std::fs::read(&file).expect("there"), second);
    // Nor is there a directory under a file.
    let mut window = showing(equipped("panels_unwritable_run"), 0.0);
    window.state_mut().keep(dir.join("none/workspaces.json")).expect("nothing there yet");
    std::fs::write(dir.join("none"), "").expect("writes");
    ask(&mut window, "save workspace mine");
    press(&mut window, Modifiers::NONE, Key::Enter);
    assert!(strip_says(&window, "the workspaces are not kept in "));
}

#[test]
fn a_key_brings_a_panel_forward_from_behind_a_tab_before_it_hides_it() {
    let mut window = showing(equipped("panels_behind"), 0.0);
    window.set_size(vec2(1400.0, 900.0));
    window.run_steps(3);
    let inspector = |window: &Harness<App>| window.query_by_label("Look at").is_some();
    let objects = |window: &Harness<App>| {
        window.query_all_by_role_and_label(Role::TextInput, "Filter").count() == 1
    };
    let on_show = |window: &Harness<App>| (objects(window), inspector(window));
    assert_eq!(on_show(&window), (false, true));
    for (key, shown) in [
        (Key::O, (true, false)),
        (Key::I, (false, true)),
        (Key::O, (true, false)),
        // Now it is hidden, and leaves its place to the other.
        (Key::O, (false, true)),
        (Key::I, (false, false)),
        (Key::O, (true, false)),
    ] {
        press(&mut window, Modifiers::NONE, key);
        window.run_steps(2);
        assert_eq!(on_show(&window), shown, "{key:?}");
    }
}

#[test]
fn a_part_added_after_the_run_is_a_reason_in_the_inspector_and_the_plot() {
    let mut window = showing(edited_later("panels_later"), 30.0);
    window.set_size(vec2(1600.0, 2400.0));
    for text in ["thermal node of leo", "plot temperature", "plot body rate x"] {
        window.state_mut().perform(text).expect("known");
    }
    window.run_steps(3);
    let why = "not computed: the files hold no temperature of leo: was it added to the scenario";
    assert_eq!(window.get_all_by_label_contains(why).count(), 2);
    window.get_by_label_contains("body rate x: not computed: the files hold no body rate x of leo");
    let texts = window.output().shapes.iter().filter_map(|s| match &s.shape {
        Shape::Text(text) => Some(text.galley.text()),
        _ => None,
    });
    assert!(texts.clone().count() > 50 && texts.clone().all(|text| !text.contains("NaN")));
}

#[test]
fn the_menus_open_a_workspace_and_choose_what_is_plotted() {
    let mut window = showing(equipped("panels_menus"), 0.0);
    window.state_mut().perform("plot altitude").expect("known");
    window.run_steps(2);
    let hit = |window: &mut Harness<App>, name: &str| {
        let at = window.get_by_role_and_label(Role::Button, name).rect().center();
        click(window, at);
        window.run_steps(2);
    };
    hit(&mut window, "Quantity");
    hit(&mut window, "speed");
    window.get_by_label("PLOT speed of leo, m/s");
    // It stays on its spacecraft when another is selected.
    window.get_by_label("stay on leo").click();
    window.run_steps(2);
    let chaser = row(&window, "chaser spacecraft").0.center();
    click(&mut window, chaser);
    window.get_by_label("PLOT speed of leo, m/s");
    window.get_by_label("stay on leo").click();
    window.run_steps(2);
    window.get_by_label("PLOT speed of chaser, m/s");
    hit(&mut window, "Quantity");
    window.get_by_label("temperature: not computed: chaser has no thermal node");
    press(&mut window, Modifiers::NONE, Key::Escape);
    hit(&mut window, "Workspace: Flight, changed");
    hit(&mut window, "Plots");
    window.get_by_label("Workspace: Plots");
    // Leo has a battery and chaser has none: the plot says so.
    window.get_by_label("battery level: not computed: chaser has no battery");
}

#[test]
fn the_cross_of_a_tab_closes_its_panel_and_the_scene_and_the_timeline_have_none() {
    let mut window = showing(equipped("panels_close"), 0.0);
    window.state_mut().perform("plot altitude").expect("known");
    window.run_steps(2);
    // At the right end of the tab.
    let close = |window: &mut Harness<App>, tab: &str| {
        let tab = window.get_by_label_contains(tab).rect();
        for off in [-10.0, 10.0] {
            click(window, tab.right_center() + vec2(off, 0.0));
        }
        window.run_steps(2);
    };
    for tab in ["INSPECTOR", "OBJECTS", "PLOT altitude", "SCENE", "TIMELINE"] {
        close(&mut window, tab);
    }
    let left: Vec<_> = tabs(&window).into_iter().map(|t| t.0).collect();
    assert_eq!(left, ["SCENE", "TIMELINE"]);
    // The panels menu's command brings one back where it was.
    let scene = window.get_by_role(Role::Image).rect();
    press(&mut window, Modifiers::NONE, Key::O);
    window.run_steps(2);
    assert!(window.get_by_role(Role::Image).rect().min.x > scene.min.x);
}

#[test]
fn panels_are_resized_and_moved_by_dragging_and_the_workspace_gives_them_back() {
    let mut window = showing(equipped("panels_drag"), 0.0);
    let scene = |window: &Harness<App>| window.get_by_role(Role::Image).rect();
    let (first, was) = (tabs(&window), scene(&window));
    window.state_mut().perform("plot altitude").expect("known");
    window.run_steps(2);
    let drag = |window: &mut Harness<App>, from: Pos2, to: Pos2| {
        window.hover_at(from);
        window.drag_at(from);
        window.hover_at(from.lerp(to, 0.5));
        window.hover_at(to);
        window.run_steps(2);
        window.drop_at(to);
        window.run_steps(3);
    };
    // The gap between the scene and the inspector.
    let gap = was.right_center() + vec2(1.5, 0.0);
    drag(&mut window, gap, gap - vec2(200.0, 0.0));
    assert!((scene(&window).width() - was.width() + 200.0).abs() < 5.0, "{}", scene(&window));
    // The inspector into the plot's panel, as a tab.
    let tab = window.get_by_label("INSPECTOR").rect().center();
    let plot = window.get_by_label_contains("PLOT").rect().center();
    drag(&mut window, tab, plot);
    let moved = window.get_by_label("INSPECTOR").rect().center();
    assert!((moved.y - plot.y).abs() < 3.0, "{moved} {plot}");
    window.get_by_label("Workspace: Flight, changed");
    ask(&mut window, "workspace flight");
    press(&mut window, Modifiers::NONE, Key::Enter);
    window.run_steps(2);
    assert_eq!((tabs(&window), scene(&window)), (first, was));
}
