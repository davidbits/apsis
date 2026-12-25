//! The command palette: every command with its key, every object and every event, found by name (ADR 0059 item 6).
use eframe::egui;
use egui::{Align2, Key, Modifiers, RichText};
use hifitime::Epoch;

use super::keys::{BINDINGS, Command};
use super::{Show, TEXT};
use crate::{
    camera::Focus,
    format,
    frame::Frame,
    objects::{Object, Objects},
    palette::Names,
    quantity::Quantity,
    recording::Recording,
};

/// Matches shown at a time, where the window is high enough for them.
const ROWS: usize = 14;
/// A row's height with the gap to the next, and the height of all else over and under the rows, points.
const ROW: f32 = 24.0;
const REST: f32 = 150.0;
const WIDTH: f32 = 640.0;

/// What a choice does.
#[derive(Clone, Debug, PartialEq)]
pub enum Target {
    Command(Command),
    /// Selects it.
    Select(Object),
    /// Selects it and looks at it.
    Object(Object),
    /// Opens a plot of it, of the spacecraft selected.
    Plot(Quantity),
    /// Opens the workspace of this name.
    Workspace(String),
    /// Saves the layout under this name.
    Save(String),
    /// Looks at it.
    Focus(Focus),
    /// Selects this spacecraft and goes to the epoch.
    Instant(usize, Epoch),
    /// To the mark of this place in the run's events.
    Mark(usize),
    Epoch(Epoch),
    Rate(f64),
    /// Shows the viewport in use in it.
    Frame(Frame),
    /// Puts the camera of the viewport in use there: yaw and pitch, rad, and the distance, m.
    Camera([f64; 3]),
}

/// The open palette.
pub struct Palette {
    text: String,
    /// Whether commands are left out.
    places: bool,
    /// What matches `text`; `None` before the search.
    found: Option<Vec<Target>>,
    /// The place in `found` of the one Enter takes.
    chosen: usize,
    /// The one to choose when the search is done again.
    kept: Option<Target>,
}

impl Palette {
    pub fn new(text: String, places: bool) -> Self {
        Self { text, places, found: None, chosen: 0, kept: None }
    }

    /// Has the search done again, as the run has gone on: Enter still takes the same, though its mark, which `mark`
    /// finds, has another place.
    pub fn renew(&mut self, mark: impl Fn(usize) -> Option<usize>) {
        let found = self.found.take().unwrap_or_default();
        self.kept = match found.into_iter().nth(self.chosen) {
            Some(Target::Mark(k)) => mark(k).map(Target::Mark),
            other => other,
        };
    }
}

/// The quantities that the palette offers to plot.
fn plots(run: &Recording) -> impl Iterator<Item = Quantity> + use<> {
    let several = if run.names.len() > 1 { run.names.len() } else { 0 };
    Quantity::PLAIN.into_iter().chain((0..several).map(Quantity::Range))
}

/// The names of all targets in `run`: the commands', the plots', those of `frames` and `objects`, the marks'.
pub(super) fn names(run: &Recording, frames: &[Frame], objects: &Objects) -> Names {
    let commands = BINDINGS.iter().map(|b| b.name.to_owned());
    let plots = plots(run).map(|quantity| format!("Plot {}", quantity.name(run)));
    let frames = frames.iter().map(|frame| format!("Frame: {}", frame.name(run)));
    let objects = objects.full_names();
    Names::new(commands.chain(plots).chain(frames).chain(objects).chain(run.events.mark_names()))
}

impl Show {
    /// Everything `text` finds; an epoch, a rate or a name to save under that is typed out comes first.
    pub(super) fn find(&self, text: &str, places: bool) -> Vec<Target> {
        let text = text.trim();
        let after = |word| text.strip_prefix(word).filter(|rest: &&str| rest.starts_with(' '));
        let (text, places) = match ["goto", "go to"].into_iter().find_map(after) {
            Some(rest) => (rest.trim(), true),
            None => (text, places),
        };
        let mut found = vec![];
        found.extend(self.epoch_of(text).ok().map(Target::Epoch));
        let rate = after("rate").or(text.ends_with('x').then_some(text));
        found.extend(rate.and_then(format::parse_rate).map(Target::Rate));
        let camera = after("camera").and_then(format::parse_camera).filter(|_| !places);
        found.extend(camera.map(Target::Camera));
        let commands = BINDINGS.len();
        let frames = commands + plots(&self.run).count();
        let objects = frames + self.frames.len();
        let marks = objects + self.objects.rows.len();
        let mut workspaces = vec![];
        if !places {
            found.extend(after("save workspace").map(|name| Target::Save(name.trim().to_owned())));
            let names: Vec<_> = self.dock.names().collect();
            let known = Names::new(names.iter().map(|name| format!("Workspace: {name}")));
            let of = |k: usize| Target::Workspace(names[k].to_owned());
            workspaces.extend(known.find(text, 0).into_iter().map(of));
        }
        let offered: Vec<_> = plots(&self.run).collect();
        let known = self.found_by.find(text, if places { objects } else { 0 });
        let named = known.into_iter().map(|k| match k {
            k if k < commands => Target::Command(BINDINGS[k].command),
            k if k < frames => Target::Plot(offered[k - commands]),
            k if k < objects => Target::Frame(self.frames[k - frames]),
            k if k < marks => Target::Object(self.objects.rows[k - objects].object),
            k => Target::Mark(k - marks),
        });
        found.extend(named);
        // After the commands when all are listed, else first: a few that match beside many events.
        let place = if text.is_empty() && !places { commands } else { 0 };
        found.splice(place..place, workspaces);
        found
    }

    /// A target's name, and its key or its epoch.
    fn describe(&self, target: &Target) -> (String, String) {
        let elapsed = |at| format!("T+{}", format::elapsed(self.seconds(at)));
        match *target {
            Target::Command(command) => {
                let binding = BINDINGS.iter().find(|b| b.command == command);
                binding.map_or_else(Default::default, |b| (b.name.into(), b.shown.into()))
            }
            Target::Select(object) | Target::Object(object) => {
                let selected = if object == self.selected { ", selected" } else { "" };
                (self.objects.name(object), format!("select and look at{selected}"))
            }
            Target::Plot(quantity) => {
                let name = &self.run.names[self.craft];
                (format!("Plot {} of {name}", quantity.name(&self.run)), "new plot".into())
            }
            Target::Workspace(ref name) => {
                let open = if *name == self.dock.current { "restore" } else { "open" };
                (format!("Workspace: {name}"), open.into())
            }
            Target::Save(ref name) => (format!("Save the layout as {name}"), "workspace".into()),
            Target::Focus(focus) => (self.name_of(focus).to_owned(), "look at".into()),
            Target::Mark(k) => {
                let mark = &self.run.events.marks[k];
                (self.run.events.name(mark.event, mark.edge), elapsed(mark.at))
            }
            Target::Instant(id, at) => (self.run.names[id].clone(), elapsed(at)),
            Target::Epoch(at) => (format!("Go to {}", format::utc(at)), elapsed(at)),
            Target::Frame(frame) => {
                (format!("Frame: {}", frame.name(&self.run)), "viewport".into())
            }
            Target::Camera([yaw, pitch, distance]) => {
                let [yaw, pitch] = [yaw, pitch].map(f64::to_degrees);
                let from = format::distance(distance);
                (format!("Look from yaw {yaw}\u{b0}, pitch {pitch}\u{b0}, {from}"), "camera".into())
            }
            Target::Rate(rate) => {
                (format!("Set the rate to {}", format::rate(rate)), "rate".into())
            }
        }
    }

    /// Shows the palette if it is open and returns what was chosen, which closes it.
    pub(super) fn palette(&mut self, ctx: &egui::Context) -> Option<Target> {
        let mut palette = self.palette.take()?;
        let mut found =
            palette.found.take().unwrap_or_else(|| self.find(&palette.text, palette.places));
        if let Some(kept) = palette.kept.take() {
            palette.chosen = found.iter().position(|target| *target == kept).unwrap_or(0);
        }
        let count = |key| ctx.input_mut(|i| i.count_and_consume_key(Modifiers::NONE, key));
        if count(Key::Escape) > 0 {
            return None;
        }
        let (down, up) = (count(Key::ArrowDown), count(Key::ArrowUp));
        let last = found.len().saturating_sub(1);
        palette.chosen = (palette.chosen + down).min(last).saturating_sub(up);
        let entered = (count(Key::Enter) > 0).then_some(palette.chosen);

        let area = egui::Area::new(egui::Id::unique("palette"))
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_TOP, [0.0, 60.0])
            .fade_in(false);
        let shown = area.show(ctx, |ui| {
            ui.visuals_mut().override_text_color = Some(TEXT);
            let frame = egui::Frame::popup(ui.style());
            frame.show(ui, |ui| self.targets(ui, &mut palette, &mut found)).inner
        });
        if let Some(target) = entered.or(shown.inner).and_then(|k| found.get(k)) {
            return Some(target.clone());
        }
        if !shown.response.clicked_elsewhere() {
            palette.found = Some(found);
            self.palette = Some(palette);
        }
        None
    }

    /// The text and what it finds; returns the place in `found` of a row clicked.
    fn targets(
        &self,
        ui: &mut egui::Ui,
        palette: &mut Palette,
        found: &mut Vec<Target>,
    ) -> Option<usize> {
        ui.set_width(WIDTH.min(ui.ctx().content_rect().width() - 40.0));
        let (title, hint) = if palette.places {
            ("GO TO", "an object, an event or an epoch")
        } else {
            ("COMMANDS", "a command, an object, an event, an epoch or a rate")
        };
        let title = ui.horizontal(|ui| {
            let title = ui.strong(title);
            ui.label(format!("selected: {}", self.objects.name(self.selected)));
            title
        });
        let title = title.inner;
        let edit = egui::TextEdit::singleline(&mut palette.text).hint_text(hint);
        let edit = ui.add(edit.desired_width(f32::INFINITY)).labelled_by(title.id);
        edit.request_focus();
        if edit.changed() {
            *found = self.find(&palette.text, palette.places);
            palette.chosen = 0;
        }
        let mut clicked = None;
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a few rows")]
        let rows = ((ui.ctx().content_rect().height() - REST) / ROW) as usize;
        let rows = rows.clamp(1, ROWS);
        // Whole pages, so that the rows stay while the choice moves.
        let first = palette.chosen / rows * rows;
        for (k, target) in found.iter().enumerate().skip(first).take(rows) {
            let (name, key) = self.describe(target);
            let row = egui::Button::selectable(k == palette.chosen, name)
                .right_text(RichText::new(key).monospace())
                .min_size(egui::vec2(ui.available_width(), 20.0))
                .truncate();
            if ui.add(row).clicked() {
                clicked = Some(k);
            }
        }
        ui.label(match found.len() {
            0 => self.nothing(&palette.text),
            n => format!(
                "{} to {} of {n}    Up and Down: choose    Enter: do    Esc: close",
                first + 1,
                n.min(first + rows)
            ),
        });
        clicked
    }

    pub(super) fn nothing(&self, text: &str) -> String {
        match (format::parse_utc(text), self.epoch_of(text)) {
            (Some(_), Err(outside)) => outside,
            _ => format!("nothing in this run is called '{text}'"),
        }
    }
}
