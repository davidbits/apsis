//! Several viewports and the ground map through the interface's own entries (ADR 0059 items 1, 3 and 8).

mod common;
mod window;

use apsis_core::frame::geodetic;
use apsis_viewer::frame::Frame;
use apsis_viewer::gui::App;
use common::{equipped, recorded};
use eframe::egui::epaint::{ClippedShape, ColorMode};
use eframe::egui::{
    Color32, Key, Modifiers, PointerButton, Pos2, Rect, Role, Shape, StrokeKind, vec2,
};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT as _, Queryable as _};
use hifitime::Unit;
use std::f64::consts::{PI, TAU};
use std::path::Path;
use window::{ask, button, caption, click, field, press, showing, type_over};

/// A day with stations and an ephemeris.
const STATIONS: &str = include_str!("../../../scenarios/leo-stations.toml");

/// The captions of the viewports and the map, from left to right, and where each is.
fn pictures(window: &Harness<App>) -> Vec<(String, Rect)> {
    let all = window.get_all_by_role(Role::Image);
    let mut all: Vec<_> =
        all.map(|n| (n.accesskit_node().label().expect("captioned"), n.rect())).collect();
    all.sort_by(|a, b| a.1.min.x.total_cmp(&b.1.min.x));
    all
}

/// What a caption says of the frame, the selection and the camera.
fn parts(caption: &str) -> [&str; 3] {
    let parts: Vec<_> = caption.split("  |  ").collect();
    [parts[1], parts[2], parts[4]]
}

/// How many texts painted in the last frame begin with `start`.
fn told(window: &Harness<App>, start: &str) -> usize {
    let text = |s: &&ClippedShape| matches!(&s.shape, Shape::Text(t) if t.galley.text().starts_with(start));
    window.output().shapes.iter().filter(text).count()
}

fn perform(window: &mut Harness<App>, text: &str) {
    window.state_mut().perform(text).expect("known");
    window.run_steps(2);
}

#[test]
fn viewports_share_the_cursor_and_the_selection_but_no_camera_and_no_frame() {
    let mut window = showing(equipped("scenes_two"), 3000.0);
    let inertial = "Earth inertial, J2000 axes";
    assert_eq!(parts(&caption(&window))[..2], [inertial, "selected: leo"]);
    press(&mut window, Modifiers::NONE, Key::V);
    window.get_by_label("SCENE 2");
    // The new one is in use.
    ask(&mut window, "frame rtn of chaser");
    press(&mut window, Modifiers::NONE, Key::Enter);
    let before = pictures(&window);
    let [first, second] = &before[..] else { panic!("{before:?}") };
    assert_eq!(parts(&first.0)[0], inertial);
    assert_eq!(parts(&second.0)[0], "RTN of chaser");

    // A drag in the first turns the camera of the first alone.
    let middle = first.1.center() + vec2(60.0, -200.0);
    window.hover_at(middle);
    button(&window, middle, PointerButton::Secondary, true);
    window.hover_at(middle + vec2(80.0, 30.0));
    window.run_steps(2);
    button(&window, middle + vec2(80.0, 30.0), PointerButton::Secondary, false);
    window.run_steps(2);
    let after = pictures(&window);
    assert_ne!(parts(&after[0].0)[2], parts(&before[0].0)[2]);
    assert_eq!(after[1].0, before[1].0);

    // The selection, made in the tree, and the epoch are for both.
    let chaser = window.get_all_by_role(Role::Button);
    let chaser = chaser.map(|n| (n.accesskit_node().label().unwrap_or_default(), n.rect()));
    let row = chaser.into_iter().find(|(name, _)| name.starts_with("chaser spacecraft"));
    let row = row.expect("in the tree").1.center();
    click(&mut window, row);
    for (caption, _) in pictures(&window) {
        assert_eq!(parts(&caption)[1], "selected: chaser");
    }
    type_over(&mut window, "UTC", "2025-06-01 12:20:00");
    // 1200 s, with the link under way: each viewport tells it.
    assert_eq!(told(&window, "lines of sight of chaser: link crosslink to chaser"), 2);

    // The drag had the first in use; the next one is the second. Closed, the first is in use again.
    press(&mut window, Modifiers::NONE, Key::Tab);
    perform(&mut window, "close the viewport");
    assert_eq!(pictures(&window).len(), 1);
    assert_eq!(parts(&caption(&window))[0], inertial);
    let refused = window.state_mut().perform("close the viewport").expect_err("refused");
    assert_eq!(refused, "the first viewport stays");
}

#[test]
fn a_viewport_closed_by_its_cross_leaves_the_commands_to_the_first() {
    let mut window = showing(equipped("scenes_cross"), 3000.0);
    press(&mut window, Modifiers::NONE, Key::V);
    let tab = window.get_by_label("SCENE 2").rect();
    // At the right end of the tab.
    for off in [-10.0, 10.0] {
        click(&mut window, tab.right_center() + vec2(off, 0.0));
    }
    assert!(window.query_by_label("SCENE 2").is_none());
    ask(&mut window, "frame rtn of chaser");
    press(&mut window, Modifiers::NONE, Key::Enter);
    assert_eq!(parts(&caption(&window))[0], "RTN of chaser");
    window.get_by_label("Frame: RTN of chaser");
}

#[test]
fn in_its_own_axes_a_spacecraft_has_a_maneuvers_vector_only_at_its_epoch() {
    let mut window = showing(equipped("scenes_push"), 3600.0);
    perform(&mut window, "chaser");
    let drawn = |window: &Harness<App>| told(window, "\u{394}v ");
    assert_eq!(drawn(&window), 1);
    perform(&mut window, "frame rtn of chaser");
    assert_eq!(drawn(&window), 1);
    type_over(&mut window, "UTC", "2025-06-01 13:00:10");
    assert_eq!(drawn(&window), 0);
    // Elsewhere it stays where it was flown.
    perform(&mut window, "frame earth inertial");
    assert_eq!(drawn(&window), 1);
}

#[test]
fn the_scene_has_half_of_the_window_in_every_workspace_that_comes_with_the_viewer() {
    let sizes = [vec2(1920.0, 1080.0), vec2(1366.0, 768.0), vec2(1000.0, 700.0)];
    for size in sizes {
        let mut window = showing(equipped("scenes_room"), 0.0);
        window.set_size(size);
        window.run_steps(3);
        for workspace in ["flight", "plots", "ground"] {
            perform(&mut window, &format!("workspace {workspace}"));
            let scenes = |window: &Harness<App>| {
                let all = pictures(window).into_iter();
                let scenes = all.filter(|(text, _)| text.starts_with("Earth  |  "));
                scenes.map(|(_, rect)| rect.area()).sum::<f32>()
            };
            let share = scenes(&window) / (size.x * size.y);
            assert!(share >= 0.5, "{workspace} at {size}: {share}");
            // A second viewport takes only of the first.
            perform(&mut window, "new viewport");
            let both = scenes(&window) / (size.x * size.y);
            assert!(both > share - 0.01, "{workspace} at {size}: {both}");
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn the_map_is_opened_by_its_key_and_tells_where_the_craft_is() {
    let mut window = showing(equipped("scenes_map"), 0.0);
    press(&mut window, Modifiers::NONE, Key::M);
    let shown = pictures(&window);
    let map = shown.iter().find(|(text, _)| text.starts_with("ground map: ")).expect("open");
    assert!(map.0.contains("leo over "), "{}", map.0);
    assert!(map.0.contains("equirectangular, WGS 84 geodetic"), "{}", map.0);
    press(&mut window, Modifiers::NONE, Key::M);
    assert_eq!(pictures(&window).len(), 1);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn the_map_says_what_span_of_the_tracks_it_draws() {
    let run = recorded(STATIONS, "scenes_span");
    let mut window = showing(run, 43_200.0);
    press(&mut window, Modifiers::NONE, Key::M);
    let map = |window: &Harness<App>| {
        let shown = pictures(window).into_iter().find(|(text, _)| text.starts_with("ground map: "));
        shown.expect("open").0
    };
    let whole = map(&window);
    assert!(whole.contains("tracks: at most 4 revolutions of the timeline's window, "), "{whole}");
    // Down to 45 minutes about noon.
    (0..5).for_each(|_| press(&mut window, Modifiers::NONE, Key::Plus));
    let near = map(&window);
    assert!(near.contains("tracks: the timeline's window, T+11:37:30 to T+12:22:30"), "{near}");
}

/// Where the map's chart is.
fn chart(window: &Harness<App>) -> Rect {
    let chart = window.output().shapes.iter().find_map(|s| match &s.shape {
        Shape::Rect(r)
            if r.stroke_kind == StrokeKind::Outside
                && r.stroke.width > 0.0
                && (r.rect.width() - 2.0 * r.rect.height()).abs() < 0.1 =>
        {
            Some(r.rect)
        }
        _ => None,
    });
    chart.expect("a chart")
}

/// The points of the lines in `color` on the map's chart, in the order they are painted.
fn lines(window: &Harness<App>, color: Color32) -> Vec<Pos2> {
    let chart = chart(window).expand(1.0);
    let lines = window.output().shapes.iter().filter_map(|s| match &s.shape {
        Shape::Path(p) if !p.closed && p.stroke.color == ColorMode::Solid(color) => Some(&p.points),
        _ => None,
    });
    lines.flatten().copied().filter(|p| chart.contains(*p)).collect()
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn with_the_cursor_outside_the_timelines_window_the_map_draws_the_span_it_tells() {
    const LEO: Color32 = Color32::from_rgb(90, 205, 255);
    let run = recorded(STATIONS, "scenes_away");
    let start = run.span().0;
    // How far `p` is from where leo is at `t` seconds.
    let off = |chart: Rect, p: Pos2, t: f64| {
        let at = start + t * Unit::Second;
        let world = run.at(at);
        let place = geodetic(&Frame::Fixed.axes(&run, at, &world).point(&world[0].position));
        let share = [place.longitude / TAU + 0.5, 0.5 - place.latitude / PI];
        let [x, y] =
            [0, 1].map(|i| f64::from(chart.min[i]) + share[i] * f64::from(chart.size()[i]));
        (f64::from(p.x) - x).hypot(f64::from(p.y) - y)
    };
    let mut window = showing(recorded(STATIONS, "scenes_away_shown"), 0.0);
    perform(&mut window, "workspace ground");
    // Six hours, moved on by a quarter at a time.
    (0..2).for_each(|_| press(&mut window, Modifiers::NONE, Key::Plus));
    for (utc, moves, bright) in [
        // An hour and a half after the cursor, then six hours.
        ("2025-06-01 12:00:00", 1, false),
        ("2025-06-01 12:00:00", 3, false),
        // From 1000 s on when the cursor is brought into sight, then 2400 s after it.
        ("2025-06-01 13:06:40", 1, true),
    ] {
        if !field(&window, "UTC").starts_with(utc) {
            type_over(&mut window, "UTC", utc);
        }
        (0..moves).for_each(|_| press(&mut window, Modifiers::NONE, Key::ArrowRight));
        let shown =
            pictures(&window).into_iter().find(|(text, _)| text.starts_with("ground map: "));
        let told = shown.expect("open").0;
        let clock = |text: &str| {
            text[..8].split(':').fold(0.0, |s, n| s * 60.0 + n.parse::<f64>().expect("a clock"))
        };
        let ends: Vec<_> = told.split("T+").skip(1).map(clock).collect();
        let (chart, dim) = (chart(&window), lines(&window, LEO.gamma_multiply(0.5)));
        for (p, t) in [(dim[0], ends[0]), (dim[dim.len() - 1], ends[1])] {
            assert!(off(chart, p, t) < 1.0, "{p} at {t} s: {told}");
        }
        let lit = lines(&window, LEO);
        assert_eq!(!lit.is_empty(), bright, "{lit:?}: {told}");
        assert!(lit.first().is_none_or(|p| off(chart, *p, ends[0]) < 1.0), "{lit:?}: {told}");
    }
}

/// In a small viewport the names crowd.
#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn no_label_covers_a_stations_marker() {
    let mut window = showing(recorded(STATIONS, "scenes_covered"), 0.0);
    perform(&mut window, "workspace ground");
    window.set_size(vec2(1000.0, 600.0));
    let mut seen = 0;
    for _ in 0..60 {
        press(&mut window, Modifiers::NONE, Key::CloseBracket);
        let mut squares = vec![];
        let mut plates = vec![];
        let shapes: Vec<_> = window.output().shapes.iter().map(|s| &s.shape).collect();
        for pair in shapes.windows(2) {
            match pair {
                [Shape::Rect(r), _] if r.rect.size() == vec2(6.0, 6.0) && r.fill.r() == 245 => {
                    squares.push(r.rect);
                }
                // Not the captions, and not the legend, which is smaller.
                [Shape::Rect(r), Shape::Text(t)]
                    if t.galley.job.sections[0].format.font_id.size > 12.5
                        && !t.galley.text().contains("  |  ") =>
                {
                    plates.push((r.rect, t.galley.text()));
                }
                _ => {}
            }
        }
        seen += squares.len() * plates.len();
        for square in squares {
            let over = plates.iter().find(|(plate, _)| plate.intersects(square));
            assert!(over.is_none(), "{square}: {over:?}");
        }
    }
    assert!(seen > 100, "{seen}");
}

#[test]
fn a_body_the_engine_has_no_axes_of_says_so_instead_of_a_map() {
    let moon = include_str!("../../../scenarios/leo-24h.toml")
        .replace("naif_id = 399, mu_m3_s2 = 3.986004418e14", "naif_id = 301, mu_m3_s2 = 4.9e12");
    let mut window = showing(recorded(&moon, "scenes_moon"), 0.0);
    press(&mut window, Modifiers::NONE, Key::M);
    window.get_by_label_contains("not computed: the engine publishes no orientation of Moon");
    window.state_mut().perform("frame moon-fixed").expect_err("no such frame");
}

#[test]
fn a_kept_workspace_has_its_viewports_frames_and_cameras() {
    let file = Path::new(env!("CARGO_TARGET_TMPDIR")).join("scenes_kept/workspaces.json");
    // Of the run of this test before.
    let _absent = std::fs::remove_file(&file);
    let mut window = showing(equipped("scenes_kept"), 0.0);
    window.state_mut().keep(file.clone()).expect("nothing there yet");
    for text in ["new viewport", "frame rtn of chaser", "camera 30 20 500", "save workspace mine"] {
        perform(&mut window, text);
    }
    let own = pictures(&window);
    assert!(own[1].0.contains("seen from 500 km, yaw 30.0°, pitch 20.0°"), "{}", own[1].0);

    let mut window = showing(equipped("scenes_kept"), 0.0);
    window.state_mut().keep(file.clone()).expect("reads");
    perform(&mut window, "workspace mine");
    assert_eq!(pictures(&window), own);
    // For a run of one spacecraft there is no chaser to look from.
    let mut window = showing(common::recording("scenes_kept_one"), 0.0);
    window.state_mut().keep(file).expect("reads");
    perform(&mut window, "workspace mine");
    assert_eq!(parts(&pictures(&window)[1].0)[0], "Earth inertial, J2000 axes");
    assert_eq!(field(&window, "UTC"), "2025-06-01 12:00:00.000");
}
