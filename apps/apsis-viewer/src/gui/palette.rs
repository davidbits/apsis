//! The command palette: every command with its key, every object and every event, found by name (ADR 0059 item 6).
use eframe::egui;
use egui::{Align2, Key, Modifiers, RichText};
use hifitime::Epoch;

use super::keys::{BINDINGS, Command};
use super::{Show, TEXT};
use crate::{camera::Focus, format, palette::Names};

/// Matches shown at a time, where the window is high enough for them.
const ROWS: usize = 14;
/// A row's height with the gap to the next, and the height of all else over and under the rows, points.
const ROW: f32 = 24.0;
const REST: f32 = 150.0;
const WIDTH: f32 = 640.0;

/// What a choice does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Target {
    Command(Command),
    Focus(Focus),
    /// To the mark of this place in the run's events.
    Mark(usize),
    Epoch(Epoch),
    Rate(f64),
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
}

impl Palette {
    pub fn new(text: String, places: bool) -> Self {
        Self { text, places, found: None, chosen: 0 }
    }
}

impl Show {
    /// The names of all targets: the commands', the objects', the marks'.
    pub(super) fn names(&self) -> Names {
        let commands = BINDINGS.iter().map(|b| b.name.to_owned());
        let objects = std::iter::once(&self.run.body.name).chain(&self.run.names).cloned();
        Names::new(commands.chain(objects).chain(self.run.events.mark_names()))
    }

    /// Everything `text` finds; an epoch or a rate typed out comes first.
    fn find(&self, text: &str, places: bool) -> Vec<Target> {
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
        let objects = BINDINGS.len();
        let marks = objects + 1 + self.run.names.len();
        found.extend(self.found_by.find(text, if places { objects } else { 0 }).into_iter().map(
            |k| match k {
                k if k < objects => Target::Command(BINDINGS[k].command),
                k if k == objects => Target::Focus(Focus::Body),
                k if k < marks => Target::Focus(Focus::Craft(k - objects - 1)),
                k => Target::Mark(k - marks),
            },
        ));
        found
    }

    /// A target's name, and its key or its epoch.
    fn describe(&self, target: Target) -> (String, String) {
        let elapsed = |at| format!("T+{}", format::elapsed(self.seconds(at)));
        match target {
            Target::Command(command) => {
                let binding = BINDINGS.iter().find(|b| b.command == command);
                binding.map_or_else(Default::default, |b| (b.name.into(), b.shown.into()))
            }
            Target::Focus(focus) => (self.name_of(focus).to_owned(), "look at".into()),
            Target::Mark(k) => {
                let mark = &self.run.events.marks[k];
                (self.run.events.name(mark.event, mark.edge), elapsed(mark.at))
            }
            Target::Epoch(at) => (format!("Go to {}", format::utc(at)), elapsed(at)),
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
            return Some(*target);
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
        let title = ui.strong(title);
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
            let (name, key) = self.describe(*target);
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

    fn nothing(&self, text: &str) -> String {
        match (format::parse_utc(text), self.epoch_of(text)) {
            (Some(_), Err(outside)) => outside,
            _ => format!("nothing in this run is called '{text}'"),
        }
    }
}
