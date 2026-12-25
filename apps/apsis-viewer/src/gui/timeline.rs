//! The timeline: the run's events in lanes over its axis, and the cursor on it (ADR 0059 item 2).
use eframe::egui;
use egui::{Align2, Color32, FontId, PointerButton, Rect, Sense, Shape, Stroke, pos2, vec2};
use hifitime::{Epoch, Unit};

use super::keys::Command;
use super::palette::Target;
use super::{CAUTION, DIM, NOW, OUTDATED, PREDICTED, Show, TEXT, WARNING, craft_color};
use crate::board::Progress;
use crate::events::{Edge, Event, Kind, Lane, When};
use crate::format;
use crate::objects::Object;
use crate::recording::Span;
use crate::source::State;
use crate::timeline::{Item, NARROW, Window, hit};

/// A lane's height, the axis's, and the width of the lanes' names, points.
const LANE: f32 = 18.0;
const AXIS: f32 = 34.0;
pub(super) const NAMES: f32 = 210.0;
/// Room for half a label at the right end, points.
pub(super) const RIGHT: f32 = 40.0;
/// Of the logarithm of the window's length for one point the wheel scrolls.
const ZOOM: f64 = 0.004;

/// The colour of an event: its spacecraft's, but for what is a warning.
pub(super) fn event_color(event: &Event) -> Color32 {
    match event.kind {
        Kind::Failure | Kind::Violation => WARNING,
        _ => craft_color(event.craft),
    }
}

/// An event's sign, on the timeline and in the scene: told apart by shape, hollow if it did not take effect.
pub(super) fn glyph(event: &Event, edge: Edge, at: egui::Pos2) -> Shape {
    let color = event_color(event);
    let corners: &[[f32; 2]] = match (event.kind, edge) {
        (_, Edge::Begin) => &[[-3.0, -5.0], [4.0, 0.0], [-3.0, 5.0]],
        (_, Edge::End) => &[[-3.5, -3.5], [3.5, -3.5], [3.5, 3.5], [-3.5, 3.5]],
        (Kind::Maneuver | Kind::Burn, _) => &[[0.0, -5.5], [5.0, 4.0], [-5.0, 4.0]],
        (Kind::Failure, _) => {
            let arm = |to: f32| {
                let line = [at + vec2(-4.0, -to), at + vec2(4.0, to)];
                Shape::line_segment(line, Stroke::new(2.0, color))
            };
            return Shape::Vec(vec![arm(4.0), arm(-4.0)]);
        }
        (Kind::Command, _) => &[[0.0, -5.0], [5.0, 0.0], [0.0, 5.0], [-5.0, 0.0]],
        _ => return Shape::circle_filled(at, 3.0, color),
    };
    let corners = corners.iter().map(|c| at + vec2(c[0], c[1])).collect();
    let fill = if event.done { color } else { Color32::BLACK };
    Shape::convex_polygon(corners, fill, Stroke::new(1.2, color))
}

/// Writes `text` at the left of `place`, cut to it.
fn write(ui: &mut egui::Ui, place: Rect, text: egui::RichText) {
    let layout = egui::Layout::left_to_right(egui::Align::Center);
    let builder = egui::UiBuilder::new().max_rect(place).layout(layout);
    ui.scope_builder(builder, |ui| ui.add(egui::Label::new(text).selectable(false).truncate()));
}

/// The end of `event` that is nearer to `at`; an instant's own epoch.
fn edge_near(event: &Event, at: Epoch) -> Option<Epoch> {
    match event.when {
        When::At(at) => Some(at),
        When::Between(ends) => ends.into_iter().flatten().min_by_key(|end| (*end - at).abs()),
    }
}

/// The wheel over an axis in `plot` zooms its window about the pointer and the middle button pans it; neither moves the
/// cursor.
pub(super) fn navigate(ui: &egui::Ui, plot: Rect, response: &egui::Response, window: &mut Window) {
    let width = f64::from(plot.width().max(1.0));
    let pan = |by: f32| -f64::from(by) / width;
    if response.dragged_by(PointerButton::Middle) {
        window.pan(pan(response.drag_delta().x) * window.length);
    }
    if let Some(pointer) = response.hover_pos().filter(|_| response.contains_pointer()) {
        let scrolled = ui.input(egui::InputState::smooth_scroll_delta);
        if scrolled != egui::Vec2::ZERO {
            let about = window.time(f64::from(pointer.x - plot.min.x), width);
            window.zoom((-f64::from(scrolled.y) * ZOOM).exp(), about);
            window.pan(pan(scrolled.x) * window.length);
        }
    }
}

impl Show {
    /// The timeline's buttons, laid out from the right, and how much it shows; returns the command of one pressed.
    pub(super) fn timeline_bar(&self, ui: &mut egui::Ui) -> Option<Target> {
        let mut asked = None;
        let play = if self.playback.playing { "Pause" } else { "Play" };
        for (name, key, command) in [
            ("Whole run", "0", Command::Whole),
            ("Next event", "]", Command::EventOn),
            ("Previous event", "[", Command::EventBack),
            (play, "Space", Command::PlayPause),
            ("Commands and keys", "Ctrl+P", Command::Palette),
        ] {
            if ui.add(egui::Button::new(name).shortcut_text(key)).clicked() {
                asked = Some(Target::Command(command));
            }
        }
        ui.separator();
        let whole = if self.window.is_whole() { ", the whole run" } else { "" };
        let length = format::elapsed(self.window.length);
        ui.add(egui::Label::new(format!("shows {length}{whole}")).truncate());
        asked
    }

    /// Draws it, and moves the cursor and the window by the pointer.
    pub(super) fn timeline(&mut self, ui: &mut egui::Ui) {
        let mut rect = ui.available_rect_before_wrap();
        if self.run.live.is_some() {
            self.head(ui, rect.with_max_y(rect.min.y + LANE));
            rect.min.y += LANE;
        }
        let lanes = self.run.events.lanes.len();
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a few rows")]
        let fit = ((rect.height() - AXIS) / LANE).max(1.0) as usize;
        let shown = lanes.min(fit);
        let rect = rect.with_max_y(rect.min.y + LANE * shown as f32 + AXIS);
        let plot = Rect::from_min_max(
            rect.min + vec2(NAMES.min(rect.width() * 0.4), 0.0),
            rect.max - vec2(RIGHT, 0.0),
        );
        let names = rect.with_max_x(plot.min.x);
        self.names_of_lanes(ui, names, shown);
        self.lanes(ui, plot, shown);
    }

    /// Of a session, whose states are shown when: from and to, and in which colours it says so.
    fn segments(&self) -> Vec<([Epoch; 2], &'static str, [Color32; 2])> {
        let run = &self.run;
        let of = |span: &Span| {
            let (text, colors) = match span.state {
                State::Recorded => ("recorded", [Color32::from_gray(70), TEXT]),
                State::Past => ("past, as predicted then", [Color32::from_gray(70), TEXT]),
                State::Predicted => ("predicted, from NOW", [PREDICTED, Color32::WHITE]),
                State::Outdated => ("OUTDATED, by a plan before", [OUTDATED, CAUTION]),
            };
            ([span.ends.0, span.ends.1], text, colors)
        };
        let mut all: Vec<_> = run.spans.iter().map(of).collect();
        let end = run.span().1;
        if end < run.planned {
            let (text, color) = match run.board.progress {
                Progress::Failed(_) => ("NOT PREDICTED, the prediction failed", WARNING),
                Progress::Stopped => ("NOT PREDICTED, the session ended", WARNING),
                _ => ("not predicted yet", DIM),
            };
            all.push(([end, run.planned], text, [Color32::TRANSPARENT, color]));
        }
        all
    }

    /// The segments in one row over the lanes.
    fn head(&self, ui: &mut egui::Ui, rect: Rect) {
        let names = NAMES.min(rect.width() * 0.4);
        let row = Rect::from_min_max(rect.min + vec2(names, 0.0), rect.max - vec2(RIGHT, 0.0));
        write(ui, rect.with_max_x(row.min.x - 8.0).with_min_x(rect.min.x + 4.0), "states".into());
        let width = f64::from(row.width().max(1.0));
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let x = |at: Epoch| {
            row.min.x + (self.window.place(self.seconds(at), width) as f32).clamp(0.0, row.width())
        };
        let painter = ui.painter_at(row);
        let segments = self.segments();
        for ([from, to], text, [fill, color]) in &segments {
            let bar = Rect::from_x_y_ranges(x(*from)..=x(*to), row.y_range().shrink(2.0));
            if bar.width() <= 0.0 {
                continue;
            }
            let line = Stroke::new(1.0, color.gamma_multiply(0.6));
            painter.rect(bar, 0.0, *fill, line, egui::StrokeKind::Inside);
            // All of it, or as far as the comma, where that has room.
            for text in [text, text.split(',').next().unwrap_or(text)] {
                let font = FontId::proportional(12.0);
                let galley = painter.layout_no_wrap(text.to_owned(), font, *color);
                if galley.size().x + 8.0 <= bar.width() {
                    painter.galley(bar.min + vec2(4.0, -1.0), galley, *color);
                    break;
                }
            }
        }
        let text: Vec<_> = segments.iter().map(|segment| segment.1).collect();
        let text = text.join("; ");
        let over = ui.interact(row, ui.scope_id().with("states"), Sense::hover());
        over.widget_info(|| {
            egui::WidgetInfo::labeled(egui::Role::Label, true, format!("states: {text}"))
        });
        over.on_hover_text(text);
    }

    /// Of a session, a line at now, and a shade over what is not of the latest prediction.
    fn now(&self, painter: &egui::Painter, plot: Rect) {
        if self.run.live.is_none() {
            return;
        }
        let width = f64::from(plot.width().max(1.0));
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let x = |at: Epoch| plot.min.x + self.window.place(self.seconds(at), width) as f32;
        let lanes = plot.with_max_y(plot.max.y - AXIS);
        let after = x(self.run.reach()).max(plot.min.x);
        if after < plot.max.x {
            painter.rect_filled(lanes.with_min_x(after), 0.0, Color32::from_black_alpha(90));
        }
        let now = x(self.run.now);
        if (plot.min.x..=plot.max.x).contains(&now) {
            painter.vline(now, plot.min.y..=lanes.max.y + 8.0, Stroke::new(2.0, NOW));
        }
    }

    /// The lanes' names, which scroll when there are more lanes than room.
    fn names_of_lanes(&mut self, ui: &mut egui::Ui, names: Rect, shown: usize) {
        let lanes = &self.run.events.lanes;
        let over = ui.interact(names, ui.scope_id().with("lanes"), Sense::hover());
        let hidden = lanes.len() - shown;
        if over.contains_pointer() {
            self.scrolled -= ui.input(|i| i.smooth_scroll_delta().y) / LANE;
        }
        self.scrolled = self.scrolled.clamp(0.0, hidden as f32);
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "from 0")]
        let first = self.scrolled.round() as usize;
        self.lane = first;
        let row = |k: usize| names.min + vec2(0.0, LANE * k as f32);
        let mut chosen = None;
        for (k, lane) in lanes[self.lane..self.lane + shown].iter().enumerate() {
            let place = Rect::from_min_size(row(k), vec2(names.width() - 8.0, LANE));
            let selected = match self.selected {
                Object::Station(k) => lane.detector == Some(k),
                object => object.craft().is_some() && object.craft() == lane.craft,
            };
            let color = if selected { Color32::WHITE } else { TEXT };
            let name = egui::RichText::new(lane.name()).color(color);
            let layout = egui::Layout::left_to_right(egui::Align::Center);
            let builder = egui::UiBuilder::new().max_rect(place).layout(layout);
            let clicked = ui.scope_builder(builder, |ui| {
                ui.spacing_mut().button_padding = vec2(4.0, 0.0);
                ui.spacing_mut().interact_size.y = LANE - 2.0;
                // Many lanes are of one spacecraft: a quiet plate.
                ui.visuals_mut().selection.bg_fill = Color32::from_gray(62);
                ui.add(egui::Button::selectable(selected, name).truncate()).clicked()
            });
            if clicked.inner {
                chosen = lane.craft;
            }
        }
        if hidden > 0 {
            let place = Rect::from_min_size(row(shown), vec2(names.width() - 8.0, LANE));
            let text = format!(
                "lanes {} to {} of {}: wheel here",
                self.lane + 1,
                self.lane + shown,
                lanes.len()
            );
            write(ui, place, text.into());
        }
        if let Some(id) = chosen {
            self.select(Object::Craft(id));
        }
    }

    /// The lanes and the axis, `shown` lanes high, and the pointer on them.
    fn lanes(&mut self, ui: &mut egui::Ui, plot: Rect, shown: usize) {
        let width = f64::from(plot.width().max(1.0));
        let response = ui.interact(plot, ui.scope_id().with("plot"), Sense::click_and_drag());
        response.widget_info(|| {
            egui::WidgetInfo::slider(true, self.seconds(self.playback.at), "timeline")
        });
        navigate(ui, plot, &response, &mut self.window);
        let lanes = self.lane..self.lane + shown;
        let items: Vec<_> =
            self.rows[lanes.clone()].iter().map(|row| row.items(&self.window, width)).collect();
        if let Some(pointer) = response.interact_pointer_pos()
            && (response.clicked()
                || response.is_pointer_button_down_on() && ui.input(|i| i.pointer.primary_down()))
        {
            self.point(plot, &items, pointer, response.clicked());
        }

        let painter = ui.painter_at(plot.expand2(vec2(40.0, 0.0)).with_min_x(plot.min.x - 24.0));
        self.axis(&painter, plot, shown);
        self.now(&painter, plot);
        for (k, (lane, items)) in
            self.run.events.lanes[lanes.clone()].iter().zip(&items).enumerate()
        {
            let row = Rect::from_min_size(
                plot.min + vec2(0.0, LANE * k as f32),
                vec2(plot.width(), LANE),
            );
            let note = match (lane.events.len(), items.is_empty()) {
                (0, _) => Some(lane.note.clone()),
                (_, true) => {
                    let [before, after] = self.rows[lanes.start + k].outside(&self.window);
                    Some(format!("none here: {before} before, {after} after"))
                }
                _ => None,
            };
            if let Some(note) = note {
                let note = egui::RichText::new(note).color(DIM).italics();
                write(ui, row.with_min_x(row.min.x + 6.0), note);
            }
            let painter = painter.with_clip_rect(row.expand2(vec2(6.0, 0.0)));
            for item in items {
                self.item(&painter, row, lane, item);
            }
        }
        self.cursor(&painter, plot);

        if let Some((event, count)) =
            response.hover_pos().and_then(|pointer| self.under(&items, plot, pointer))
        {
            let mut text = self.run.events.name(event, Edge::Whole);
            if count > 1 {
                text = format!("{count} events, the first: {text}");
            }
            response.on_hover_text_at_pointer(text);
        }
    }

    /// The epoch at `x` of the screen on an axis in `plot` that shows `window`.
    pub(super) fn epoch_under(&self, plot: Rect, window: &Window, x: f32) -> Epoch {
        let (start, end) = self.playback.span;
        let width = f64::from(plot.width().max(1.0));
        let x = f64::from(x - plot.min.x).clamp(0.0, width);
        // The end itself, not the end as `f64` seconds.
        let last = x >= width && window.ends();
        if last { end } else { start + window.time(x, width) * Unit::Second }
    }

    /// Moves the cursor to `pointer`; a click on an event is for its very epoch and selects its spacecraft.
    fn point(&mut self, plot: Rect, items: &[Vec<Item>], pointer: egui::Pos2, clicked: bool) {
        let width = f64::from(plot.width().max(1.0));
        let x = f64::from(pointer.x - plot.min.x).clamp(0.0, width);
        let at = self.epoch_under(plot, &self.window, pointer.x);
        let event = self.under(items, plot, pointer).filter(|_| clicked).map(|(event, _)| event);
        let exact = event.and_then(|event| edge_near(&self.run.events.all[event], at));
        let near = |at: &Epoch| (self.window.place(self.seconds(*at), width) - x).abs() <= NARROW;
        self.playback.seek(exact.filter(near).unwrap_or(at));
        if let Some(event) = event {
            self.select(Object::Craft(self.run.events.all[event].craft));
        }
    }

    fn cursor(&self, painter: &egui::Painter, plot: Rect) {
        let width = f64::from(plot.width().max(1.0));
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let now = self.window.place(self.seconds(self.playback.at), width) as f32;
        if (0.0..=plot.width()).contains(&now) {
            let (x, foot) = (plot.min.x + now, plot.max.y - AXIS + 14.0);
            painter.vline(x, plot.min.y..=foot, Stroke::new(1.5, Color32::WHITE));
            let head = [[-5.0, 0.0], [5.0, 0.0], [0.0, -7.0]].map(|c| pos2(x + c[0], foot + c[1]));
            painter.add(Shape::convex_polygon(head.to_vec(), Color32::WHITE, Stroke::NONE));
        }
    }

    /// The first event of the item under `pointer`, and how many it stands for.
    fn under(
        &self,
        items: &[Vec<Item>],
        plot: Rect,
        pointer: egui::Pos2,
    ) -> Option<(usize, usize)> {
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a lane")]
        let row = ((pointer.y - plot.min.y).max(0.0) / LANE) as usize;
        let items = items.get(row)?;
        let item = &items[hit(items, f64::from(pointer.x - plot.min.x))?];
        Some((self.run.events.lanes[self.lane + row].events[item.first], item.count))
    }

    fn axis(&self, painter: &egui::Painter, plot: Rect, shown: usize) {
        let width = f64::from(plot.width().max(1.0));
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let x = |at: f64| plot.min.x + self.window.place(at, width) as f32;
        let foot = plot.max.y - AXIS;
        let step = format::tick(110.0 / width * self.window.length);
        for t in self.window.ticks(step) {
            painter.vline(x(t), plot.min.y..=foot, Stroke::new(1.0, Color32::from_gray(48)));
            painter.vline(x(t), foot + 8.0..=foot + 14.0, Stroke::new(1.0, TEXT));
            let label = format!("T+{}", format::clock(t, step));
            let below = pos2(x(t), foot + 15.0);
            painter.text(below, Align2::CENTER_TOP, label, FontId::monospace(12.0), TEXT);
        }
        for k in 0..=shown {
            let y = plot.min.y + LANE * k as f32;
            painter.hline(plot.x_range(), y, Stroke::new(1.0, Color32::from_gray(40)));
        }
        let bar = Rect::from_min_max(pos2(plot.min.x, foot + 1.0), pos2(plot.max.x, foot + 8.0));
        let now = x(self.seconds(self.playback.at)).clamp(bar.min.x, bar.max.x);
        painter.rect_filled(bar, 0.0, Color32::from_gray(75));
        painter.rect_filled(bar.with_max_x(now), 0.0, Color32::from_gray(135));
    }

    fn item(&self, painter: &egui::Painter, row: Rect, lane: &Lane, item: &Item) {
        const EDGE: f32 = 8.0;
        let event = &self.run.events.all[lane.events[item.first]];
        let color = event_color(event);
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let x = item.x.map(|x| (x as f32).clamp(-EDGE, row.width() + EDGE) + row.min.x);
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let room = item.room as f32;
        let text = |at: f32, room: f32, text: String, color: Color32| {
            let galley = painter.layout_no_wrap(text, FontId::proportional(12.0), color);
            if galley.size().x <= room {
                let y = row.center().y - galley.size().y / 2.0;
                painter.galley(pos2(at, y), galley, color);
            }
        };
        let bar = Rect::from_x_y_ranges(x[0]..=x[1].max(x[0] + 2.0), row.y_range().shrink(3.0));
        // Glyphs may reach over the ends of the row, bars not.
        let inside = painter.with_clip_rect(row);
        if item.count > 1 {
            inside.rect_filled(bar, 0.0, color);
            text(bar.max.x + 4.0, room - 8.0, format!("\u{d7}{}", item.count), TEXT);
            return;
        }
        match event.when {
            When::At(_) => {
                painter.add(glyph(event, Edge::Whole, pos2(x[0], row.center().y)));
                text(x[0] + 8.0, room - 14.0, event.what.clone(), TEXT);
            }
            When::Between(_) => {
                let dark = Color32::from_gray(27).lerp_to_gamma(color, 0.35);
                inside.rect(bar, 0.0, dark, Stroke::new(1.0, color), egui::StrokeKind::Inside);
                let sight = bar.intersect(row);
                // A burn says that it is not as recorded, in its bar or beside it.
                if event.kind == Kind::Burn && sight.width() < 300.0 {
                    text(sight.max.x + 4.0, room - 8.0, event.what.clone(), TEXT);
                    return;
                }
                text(sight.min.x + 4.0, sight.width() - 7.0, event.what.clone(), Color32::WHITE);
            }
        }
    }
}
