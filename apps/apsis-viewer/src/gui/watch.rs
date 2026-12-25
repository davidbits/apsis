//! The margin board and the alert list (ADR 0059 item 5).
use eframe::egui;
use egui::{Color32, RichText, vec2};

use super::palette::Target;
use super::{CAUTION, DIM, Show, TEXT, WARNING, craft_color};
use crate::alerts::{Alert, HOLDS, Level};
use crate::board::{Progress, Row};
use crate::events::{Edge, margin_unit};
use crate::format;
use crate::source::State;

/// A row's height, points, and the widths of what is before its text.
const ROW: f32 = 20.0;
const TIME: f32 = 152.0;
const WORD: f32 = 70.0;
const VALUE: f32 = 104.0;

/// `text` in black on the colour of a caution.
pub(super) fn plate(text: impl Into<String>) -> RichText {
    RichText::new(text).color(Color32::BLACK).background_color(CAUTION)
}

/// `cells`, each its width with its text, drawn over a button that is all of the row; the last has what is left.
fn row(ui: &mut egui::Ui, on: bool, name: &str, cells: &[(f32, RichText)]) -> egui::Response {
    let size = vec2(ui.available_width(), ROW);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    response.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, on, name));
    let fill = match (on, response.hovered()) {
        (true, _) => Color32::from_gray(62),
        (false, true) => Color32::from_gray(45),
        _ => Color32::TRANSPARENT,
    };
    ui.painter().rect_filled(rect, 2.0, fill);
    let mut left = rect.min.x + 4.0;
    for (width, text) in cells {
        let place = rect.with_min_x(left).with_max_x((left + width - 6.0).min(rect.max.x));
        left += width;
        if place.width() > 0.0 {
            let layout = egui::Layout::left_to_right(egui::Align::Center);
            let builder = egui::UiBuilder::new().max_rect(place).layout(layout);
            let label = egui::Label::new(text.clone()).selectable(false).truncate();
            ui.scope_builder(builder, |ui| ui.add(label));
        }
    }
    response.on_hover_text(name)
}

fn elapsed(seconds: f64) -> String {
    format!("T+{}", format::elapsed(seconds))
}

impl Show {
    /// What the board is of and how far that goes; the second is what is wrong with it.
    fn board_title(&self) -> (String, Option<String>) {
        let board = &self.run.board;
        let [from, to] = [board.span.0, board.span.1].map(|at| elapsed(self.seconds(at)));
        let to_go = elapsed(self.seconds(self.run.planned));
        match (board.state, &board.progress) {
            (State::Recorded, _) => (format!("Least over the run, {from} to {to}"), None),
            (State::Outdated, progress) => {
                let text = format!("Least from {from} to {to} by the plan before");
                let why = match progress {
                    Progress::Stopped => {
                        "the session ended before the latest plan had a prediction"
                    }
                    _ => "the latest plan has no prediction yet",
                };
                (text, Some(format!("OUTDATED: {why}")))
            }
            (_, Progress::Awaited) => ("No part of the prediction is out yet".to_owned(), None),
            (_, Progress::Growing) => {
                (format!("Least so far, to {to}; the plan ends at {to_go}"), None)
            }
            (_, Progress::Whole) => {
                (format!("Least over the whole prediction, {from} to {to}"), None)
            }
            (_, Progress::Failed(_) | Progress::Stopped) => {
                let text = if self.run.predicted() {
                    format!("Least from {from} to {to}, where the prediction stopped")
                } else {
                    "No part of the prediction came out".to_owned()
                };
                let why = match &board.progress {
                    Progress::Failed(why) => format!("PREDICTION FAILED: {why}"),
                    _ => format!("PREDICTION STOPPED: the session ended; the plan ends at {to_go}"),
                };
                (text, Some(why))
            }
        }
    }

    /// Draws the margin board; returns what is asked for in it.
    pub(super) fn margins(&self, ui: &mut egui::Ui) -> Option<Target> {
        let (title, wrong) = self.board_title();
        if let Some(wrong) = wrong {
            ui.add(egui::Label::new(plate(wrong)).truncate());
        }
        ui.add(egui::Label::new(RichText::new(title).color(DIM)).truncate());
        let rows = &self.run.board.rows;
        if rows.is_empty() {
            ui.label("not computed: the scenario has no constraints");
            return None;
        }
        ui.spacing_mut().item_spacing.y = 0.0;
        let mut asked = None;
        let area = egui::ScrollArea::vertical().auto_shrink(false);
        area.show_rows(ui, ROW, rows.len(), |ui, range| {
            for row in &rows[range] {
                asked = self.margin(ui, row).or(asked.take());
            }
        });
        asked
    }

    /// One constraint; returns the place of its least margin when it is clicked.
    fn margin(&self, ui: &mut egui::Ui, own: &Row) -> Option<Target> {
        let term = &self.run.physics.constraints[own.constraint];
        let craft = term.spacecraft.0 as usize;
        let name = format!("{} {}", term.name, self.run.names[craft]);
        let counted = if own.counted { ", counted from the plan's start" } else { "" };
        let Some((least, at)) = own.least else {
            let words = match self.run.board.progress {
                Progress::Failed(_) => "no margin: the prediction failed",
                Progress::Stopped => "no margin: the session ended",
                _ => "no margin yet",
            };
            let cells = [(f32::INFINITY, RichText::new(format!("{name}: {words}")).color(DIM))];
            row(ui, false, &format!("{name}: {words}{counted}"), &cells);
            return None;
        };
        let violated = least < 0.0;
        let (word, color) = if violated { ("VIOLATED", WARNING) } else { ("met", TEXT) };
        let value = margin_unit(&term.kind).with(least);
        let when = elapsed(self.seconds(at));
        let cells = [
            (WORD, RichText::new(word).color(color)),
            (VALUE, RichText::new(&value).monospace().color(color)),
            (TIME, RichText::new(&when).monospace()),
            (f32::INFINITY, RichText::new(format!("{name}{counted}")).color(craft_color(craft))),
        ];
        let text = format!("{name}: {word}, least margin {value} at {when}{counted}");
        let on = self.playback.at == at && self.craft == craft;
        row(ui, on, &text, &cells).clicked().then_some(Target::Instant(craft, at))
    }

    pub(super) fn alerts_held(&self) -> String {
        match self.run.alerts.all.len() {
            1 => "1 alert".to_owned(),
            n => format!("{n} alerts"),
        }
    }

    /// How many alerts there are of each level.
    pub(super) fn alert_counts(&self) -> String {
        let [warnings, cautions, status] = self.run.alerts.counts;
        format!("{warnings} warning, {cautions} caution, {status} status")
    }

    /// Draws the alert list; returns what is asked for in it.
    pub(super) fn alerts(&self, ui: &mut egui::Ui) -> Option<Target> {
        let alerts = &self.run.alerts;
        let text = format!("{} in time order: {}", self.alerts_held(), self.alert_counts());
        ui.add(egui::Label::new(text).truncate());
        let holds = format!("The list holds {HOLDS}; past that the earliest are left out: ");
        let holds = match alerts.dropped {
            0 => RichText::new(format!("{holds}none so far")).color(DIM),
            n => plate(format!("{holds}{n}")),
        };
        ui.add(egui::Label::new(holds).truncate());
        if alerts.all.is_empty() {
            ui.label(match self.run.board.progress {
                Progress::Awaited => "none: no part of the prediction is out yet",
                Progress::Failed(_) | Progress::Stopped if self.run.predicted() => {
                    "none up to where the prediction stopped"
                }
                Progress::Failed(_) | Progress::Stopped => {
                    "none: the latest plan has no prediction"
                }
                Progress::Growing => "none up to here: more of the prediction is to come",
                Progress::Whole => {
                    "none: no violation, and no subsystem filled, emptied or fired a rule"
                }
            });
            return None;
        }
        ui.spacing_mut().item_spacing.y = 0.0;
        let mut asked = None;
        let area = egui::ScrollArea::vertical().auto_shrink(false);
        area.show_rows(ui, ROW, alerts.all.len(), |ui, range| {
            for alert in &alerts.all[range] {
                asked = self.alert(ui, *alert).or(asked.take());
            }
        });
        asked
    }

    fn alert(&self, ui: &mut egui::Ui, alert: Alert) -> Option<Target> {
        let events = &self.run.events;
        let event = &events.all[alert.event];
        let (word, color) = match alert.level {
            Level::Warning => ("WARNING", WARNING),
            Level::Caution => ("CAUTION", CAUTION),
            Level::Status => ("STATUS", TEXT),
        };
        let (at, name) = (alert.at, events.name(alert.event, Edge::Whole));
        let when = elapsed(self.seconds(at));
        let cells = [
            (TIME, RichText::new(&when).monospace()),
            (WORD, RichText::new(word).color(color)),
            (f32::INFINITY, RichText::new(&name)),
        ];
        let on = self.playback.at == at && self.craft == event.craft;
        let text = format!("{when} {word} {name}");
        row(ui, on, &text, &cells).clicked().then_some(Target::Instant(event.craft, at))
    }
}
