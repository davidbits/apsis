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

/// What the palette looks for.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Search {
    text: String,
    /// Whether commands are left out.
    places: bool,
}

impl Search {
    pub fn new(text: String, places: bool) -> Self {
        Self { text, places }
    }

    /// What is looked for among the names, and whether only among objects and events.
    fn named(&self) -> (&str, bool) {
        let text = self.text.trim();
        match ["goto", "go to"].into_iter().find_map(|word| after(text, word)) {
            Some(rest) => (rest.trim(), true),
            None => (text, self.places),
        }
    }

    /// The places of what it finds in `names`, those of [`names`] for `run` and `frames`.
    pub fn find(&self, run: &Recording, frames: &[Frame], names: &Names) -> Vec<usize> {
        let (text, places) = self.named();
        let from = if places { BINDINGS.len() + plots(run).count() + frames.len() } else { 0 };
        names.find(text, from)
    }
}

/// What follows `word` in `text`.
fn after<'a>(text: &'a str, word: &str) -> Option<&'a str> {
    text.strip_prefix(word).filter(|rest| rest.starts_with(' '))
}

/// What a search finds, the best first. What is found by its name stays a place among the names, as there may be 1e5.
pub(super) struct Found {
    named: Vec<usize>,
    /// How many of `named` come before `typed`.
    ahead: usize,
    /// What is typed out, and the workspaces.
    typed: Vec<Target>,
}

impl Found {
    fn len(&self) -> usize {
        self.named.len() + self.typed.len()
    }
}

/// The open palette.
pub struct Palette {
    pub search: Search,
    /// `None` before the search.
    found: Option<Found>,
    /// The place in `found` of the one Enter takes.
    chosen: usize,
    /// The one to choose when the search is done again.
    kept: Option<Target>,
}

impl Palette {
    pub fn new(text: String, places: bool) -> Self {
        Self { search: Search::new(text, places), found: None, chosen: 0, kept: None }
    }
}

/// The quantities that the palette offers to plot.
fn plots(run: &Recording) -> impl Iterator<Item = Quantity> + use<> {
    let several = if run.names.len() > 1 { run.names.len() } else { 0 };
    let margins = (0..run.physics.constraints.len()).map(Quantity::Margin);
    Quantity::PLAIN.into_iter().chain((0..several).map(Quantity::Range)).chain(margins)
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
    /// Everything `search` finds, `named` being what it finds by name if that is known; an epoch, a rate or a name to
    /// save under that is typed out comes first.
    pub(super) fn find(&self, search: &Search, named: Option<Vec<usize>>) -> Found {
        let (text, places) = search.named();
        let mut typed = vec![];
        if !places {
            let names: Vec<_> = self.dock.names().collect();
            let known = Names::new(names.iter().map(|name| format!("Workspace: {name}")));
            let of = |k: usize| Target::Workspace(names[k].to_owned());
            typed.extend(known.find(text, 0).into_iter().map(of));
        }
        typed.extend(self.epoch_of(text).ok().map(Target::Epoch));
        let rate = after(text, "rate").or(text.ends_with('x').then_some(text));
        typed.extend(rate.and_then(format::parse_rate).map(Target::Rate));
        if !places {
            let camera = after(text, "camera").and_then(format::parse_camera);
            typed.extend(camera.map(Target::Camera));
            let save = after(text, "save workspace");
            typed.extend(save.map(|name| Target::Save(name.trim().to_owned())));
        }
        let named = named.unwrap_or_else(|| search.find(&self.run, &self.frames, &self.found_by));
        // After the commands when all are listed, else first: a few that match beside many events.
        let ahead = if text.is_empty() && !places { BINDINGS.len() } else { 0 };
        Found { named, ahead, typed }
    }

    /// The first places among the names of the plots, the frames, the objects and the marks.
    fn named_from(&self) -> [usize; 4] {
        let plots_from = BINDINGS.len();
        let frames = plots_from + plots(&self.run).count();
        let objects = frames + self.frames.len();
        [plots_from, frames, objects, objects + self.objects.rows.len()]
    }

    /// The target in place `k` of `found`.
    pub(super) fn target(&self, found: &Found, k: usize) -> Option<Target> {
        let typed = k.checked_sub(found.ahead).and_then(|k| found.typed.get(k));
        if let Some(target) = typed {
            return Some(target.clone());
        }
        let k = if k < found.ahead { k } else { k - found.typed.len() };
        let [plots_from, frames, objects, marks] = self.named_from();
        Some(match *found.named.get(k)? {
            k if k < plots_from => Target::Command(BINDINGS[k].command),
            k if k < frames => Target::Plot(plots(&self.run).nth(k - plots_from)?),
            k if k < objects => Target::Frame(self.frames[k - frames]),
            k if k < marks => Target::Object(self.objects.rows[k - objects].object),
            k => Target::Mark(k - marks),
        })
    }

    /// The place of `target` in `found`.
    fn place(&self, found: &Found, target: &Target) -> Option<usize> {
        if let Target::Mark(k) = target {
            let name = self.named_from()[3] + k;
            let place = found.named.iter().position(|named| *named == name)?;
            return Some(if place < found.ahead { place } else { place + found.typed.len() });
        }
        (0..found.len()).find(|k| self.target(found, *k).as_ref() == Some(target))
    }

    /// The target that Enter takes in the open palette.
    pub(super) fn chosen(&self) -> Option<Target> {
        let palette = self.palette.as_ref()?;
        self.target(palette.found.as_ref()?, palette.chosen)
    }

    /// Goes on with the run as it is now in the open palette, where Enter still takes `chosen`; `found` is what a search
    /// found in it by name.
    pub(super) fn renew_palette(
        &mut self,
        chosen: Option<Target>,
        found: Option<(Search, Vec<usize>)>,
    ) {
        let Some(mut palette) = self.palette.take() else { return };
        palette.kept = chosen.or(palette.kept);
        // Of another text, typed since, it is no use.
        let named = found.filter(|(search, _)| *search == palette.search).map(|(_, named)| named);
        palette.found = Some(self.find(&palette.search, named));
        self.palette = Some(palette);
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
                let name = &self.run.names[quantity.owner(&self.run).unwrap_or(self.craft)];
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
        let mut found = palette.found.take().unwrap_or_else(|| self.find(&palette.search, None));
        if let Some(kept) = palette.kept.take() {
            palette.chosen = self.place(&found, &kept).unwrap_or(0);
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
        let target = entered.or(shown.inner).and_then(|k| self.target(&found, k));
        if target.is_some() {
            return target;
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
        found: &mut Found,
    ) -> Option<usize> {
        ui.set_width(WIDTH.min(ui.ctx().content_rect().width() - 40.0));
        let (title, hint) = if palette.search.places {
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
        let edit = egui::TextEdit::singleline(&mut palette.search.text).hint_text(hint);
        let edit = ui.add(edit.desired_width(f32::INFINITY)).labelled_by(title.id);
        edit.request_focus();
        if edit.changed() {
            *found = self.find(&palette.search, None);
            palette.chosen = 0;
        }
        let mut clicked = None;
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a few rows")]
        let rows = ((ui.ctx().content_rect().height() - REST) / ROW) as usize;
        let rows = rows.clamp(1, ROWS);
        // Whole pages, so that the rows stay while the choice moves.
        let first = palette.chosen / rows * rows;
        let shown = (first..first + rows).map_while(|k| Some((k, self.target(found, k)?)));
        for (k, target) in shown {
            let (name, key) = self.describe(&target);
            let row = egui::Button::selectable(k == palette.chosen, name)
                .right_text(RichText::new(key).monospace())
                .min_size(egui::vec2(ui.available_width(), 20.0))
                .truncate();
            if ui.add(row).clicked() {
                clicked = Some(k);
            }
        }
        ui.label(match found.len() {
            0 => self.nothing(&palette.search.text),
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
