//! The interface in a window that is not there, and what a user does and sees in it.
#![allow(dead_code, reason = "each test binary uses a part")]

use apsis_viewer::gui::{Aim, App};
use apsis_viewer::recording::Recording;
use eframe::egui::{Event, Key, Modifiers, PointerButton, Pos2, Rect, Role, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT as _, Queryable as _};
use hifitime::Unit;

use crate::common::recording;

/// The interface on `leo-24h`, `at` seconds into it.
pub fn window(name: &str, at: f64) -> Harness<'static, App> {
    showing(recording(name), at)
}

/// The interface on `run`, `at` seconds into it.
pub fn showing(run: Recording, at: f64) -> Harness<'static, App> {
    let start = run.span().0;
    let app = App::open(run, start + at * Unit::Second, Aim::default());
    let mut window = Harness::builder()
        .with_size(vec2(1600.0, 900.0))
        .build_ui_state(|ui, app: &mut App| app.frame(ui), app);
    window.run_steps(2);
    window
}

/// What the strip's field `name` shows.
pub fn field(window: &Harness<App>, name: &str) -> String {
    window.get_by_role_and_label(Role::TextInput, name).value().expect("a value")
}

pub fn press(window: &mut Harness<App>, modifiers: Modifiers, key: Key) {
    window.key_press_modifiers(modifiers, key);
    window.run_steps(2);
}

/// The viewport's caption, which tells where the camera is.
pub fn caption(window: &Harness<App>) -> String {
    let node = window.get_by_role(Role::Image);
    node.accesskit_node().label().expect("captioned")
}

pub fn timeline(window: &Harness<App>) -> Rect {
    window.get_by_role_and_label(Role::Slider, "timeline").rect()
}

pub fn button(window: &Harness<App>, pos: Pos2, button: PointerButton, pressed: bool) {
    window.event(Event::PointerButton { pos, button, pressed, modifiers: Modifiers::NONE });
}

/// Types `text` over the field `name`.
pub fn type_over(window: &mut Harness<App>, name: &str, text: &str) {
    window.get_by_role_and_label(Role::TextInput, name).click();
    window.run_steps(2);
    window.key_press_modifiers(Modifiers::COMMAND, Key::A);
    window.event(Event::Text(text.into()));
    window.run_steps(2);
    press(window, Modifiers::NONE, Key::Enter);
}

/// Opens the palette by its key and types `text`.
pub fn ask(window: &mut Harness<App>, text: &str) {
    press(window, Modifiers::COMMAND, Key::P);
    window.event(Event::Text(text.into()));
    window.run_steps(2);
}

/// Whether the strip at the top has a text that contains `text`: the panels tell some of it too.
pub fn strip_says(window: &Harness<App>, text: &str) -> bool {
    // Over the scene's tab.
    let scenes = window.query_all_by_role(Role::Image).map(|scene| scene.rect().min.y - 22.0);
    let foot = scenes.fold(f32::INFINITY, f32::min);
    window.query_all_by_label_contains(text).any(|node| node.rect().center().y < foot)
}

pub fn click(window: &mut Harness<App>, at: Pos2) {
    window.hover_at(at);
    window.drag_at(at);
    window.drop_at(at);
    window.run_steps(2);
}
