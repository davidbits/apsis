//! The timeline: the run's events in lanes over its axis, and the cursor on it (ADR 0059 item 2).
use eframe::egui;
use egui::{Align2, Color32, FontId, PointerButton, Rect, Sense, Shape, Stroke, pos2, vec2};
use hifitime::{Epoch, Unit};

use super::keys::Command;
use super::{Show, TEXT, WARNING, craft_color};
use crate::events::{Edge, Event, Kind, Lane, When};
use crate::format;
use crate::timeline::{Item, NARROW, hit};

/// A lane's height, the axis's, and the width of the lanes' names, points.
const LANE: f32 = 18.0;
const AXIS: f32 = 34.0;
const NAMES: f32 = 190.0;
/// Of the window's height, for the lanes at most: the scene keeps more than half of it.
const SHARE: f32 = 0.3;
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

impl Show {
    /// Draws it, moves the cursor and the window by the pointer, and returns the command of a button pressed.
    pub(super) fn timeline(&mut self, ui: &mut egui::Ui) -> Option<Command> {
        let mut asked = None;
        ui.horizontal(|ui| {
            ui.strong("TIMELINE");
            let play = if self.playback.playing { "Pause" } else { "Play" };
            for (name, key, command) in [
                ("Commands and keys", "Ctrl+P", Command::Palette),
                (play, "Space", Command::PlayPause),
                ("Previous event", "[", Command::EventBack),
                ("Next event", "]", Command::EventOn),
                ("Whole run", "0", Command::Whole),
            ] {
                if ui.add(egui::Button::new(name).shortcut_text(key)).clicked() {
                    asked = Some(command);
                }
            }
            ui.separator();
            let whole = if self.window.is_whole() { ", the whole run" } else { "" };
            let length = format::elapsed(self.window.length);
            ui.add(egui::Label::new(format!("shows {length}{whole}")).truncate());
        });

        let lanes = self.run.events.lanes.len();
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a few rows")]
        let fit = (ui.ctx().content_rect().height() * SHARE / LANE) as usize;
        let shown = lanes.min(fit.max(1));
        let height = LANE * shown as f32 + AXIS;
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), height), Sense::hover());
        // Room for half a label at the right end.
        let plot = Rect::from_min_max(
            rect.min + vec2(NAMES.min(rect.width() * 0.4), 0.0),
            rect.max - vec2(40.0, 0.0),
        );
        let names = rect.with_max_x(plot.min.x);
        self.names_of_lanes(ui, names, shown);
        self.plot(ui, plot, shown);
        asked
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
        for (k, lane) in lanes[self.lane..self.lane + shown].iter().enumerate() {
            let place = Rect::from_min_size(row(k), vec2(names.width() - 8.0, LANE));
            let name = format!("{} {}", lane.kind.name(), lane.of);
            write(ui, place, egui::RichText::new(name.trim_end()));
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
    }

    /// The lanes and the axis, `shown` lanes high, and the pointer on them.
    fn plot(&mut self, ui: &mut egui::Ui, plot: Rect, shown: usize) {
        let width = f64::from(plot.width().max(1.0));
        let response = ui.interact(plot, ui.scope_id().with("plot"), Sense::click_and_drag());
        response.widget_info(|| {
            egui::WidgetInfo::slider(true, self.seconds(self.playback.at), "timeline")
        });
        self.move_window(ui, plot, &response);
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
        for (k, (lane, items)) in self.run.events.lanes[lanes].iter().zip(&items).enumerate() {
            let row = Rect::from_min_size(
                plot.min + vec2(0.0, LANE * k as f32),
                vec2(plot.width(), LANE),
            );
            if lane.events.is_empty() {
                let note = egui::RichText::new(&lane.note).color(Color32::from_gray(165)).italics();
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

    /// The wheel zooms about the pointer and the middle button pans; neither moves the cursor.
    fn move_window(&mut self, ui: &egui::Ui, plot: Rect, response: &egui::Response) {
        let width = f64::from(plot.width().max(1.0));
        let pan = |by: f32| -f64::from(by) / width;
        if response.dragged_by(PointerButton::Middle) {
            self.window.pan(pan(response.drag_delta().x) * self.window.length);
        }
        if let Some(pointer) = response.hover_pos().filter(|_| response.contains_pointer()) {
            let scrolled = ui.input(egui::InputState::smooth_scroll_delta);
            if scrolled != egui::Vec2::ZERO {
                let about = self.window.time(f64::from(pointer.x - plot.min.x), width);
                self.window.zoom((-f64::from(scrolled.y) * ZOOM).exp(), about);
                self.window.pan(pan(scrolled.x) * self.window.length);
            }
        }
    }

    /// Moves the cursor to `pointer`; a click on an event is for its very epoch.
    fn point(&mut self, plot: Rect, items: &[Vec<Item>], pointer: egui::Pos2, clicked: bool) {
        let (start, end) = self.playback.span;
        let width = f64::from(plot.width().max(1.0));
        let x = f64::from(pointer.x - plot.min.x).clamp(0.0, width);
        // The end itself, not the end as `f64` seconds.
        let last = x >= width && self.window.ends();
        let at = if last { end } else { start + self.window.time(x, width) * Unit::Second };
        let event = self.under(items, plot, pointer).filter(|_| clicked).map(|(event, _)| event);
        let exact = event.and_then(|event| edge_near(&self.run.events.all[event], at));
        let near = |at: &Epoch| (self.window.place(self.seconds(*at), width) - x).abs() <= NARROW;
        self.playback.seek(exact.filter(near).unwrap_or(at));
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
                text(sight.min.x + 4.0, sight.width() - 7.0, event.what.clone(), Color32::WHITE);
            }
        }
    }
}
