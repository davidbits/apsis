//! Plots of a spacecraft's quantities against time, on the timeline's axis and with its cursor (ADR 0059 item 5).
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Duration;

use eframe::egui;
use egui::{
    Align2, Color32, FontId, PointerButton, Pos2, Rect, RichText, Sense, Stroke, pos2, vec2,
};
use egui_plot::{HLine, Line, LineStyle, PlotPoints, Points, VLine};
use egui_tiles::TileId;

use super::dock::Plot;
use super::timeline::{NAMES, RIGHT, navigate};
use super::{DIM, Show, TEXT, WARNING, craft_color};
use crate::format;
use crate::plot::{Curve, reduce};
use crate::quantity::{Quantity, band};
use crate::recording::Recording;
use crate::source::State;
use crate::timeline::Window;

/// The axis under a plot, and the places of its values' labels, points.
const FOOT: f32 = 18.0;
const LABELS: f32 = 70.0;
/// Samples this far apart are marked, points: between them the line is only a line.
const APART: f64 = 8.0;

/// A series, or who evaluates it.
enum Series {
    Ready(Result<Curve, String>),
    Coming(JoinHandle<Result<Curve, String>>),
}

/// A series on show, with the line last drawn of it.
pub(super) struct Drawn {
    curve: Series,
    /// For this window and this many columns.
    line: Option<(Window, usize, Vec<[f64; 2]>)>,
    /// Whether a plot has shown it since the last frame.
    pub used: bool,
}

impl Drawn {
    /// The series of `quantity` of spacecraft `id`: evaluated now, or by a thread of its own when that may take longer
    /// than a frame.
    pub fn new(run: &Arc<Recording>, (id, quantity): (usize, Quantity)) -> Self {
        if !quantity.by_rows() || quantity.absent(run, id).is_some() {
            return Self::ready(run, (id, quantity));
        }
        let run = Arc::clone(run);
        let curve = Series::Coming(thread::spawn(move || quantity.curve(&run, id)));
        Self { curve, line: None, used: true }
    }

    /// The series, evaluated now.
    pub fn ready(run: &Recording, (id, quantity): (usize, Quantity)) -> Self {
        Self { curve: Series::Ready(quantity.curve(run, id)), line: None, used: true }
    }

    /// Has the series ready.
    pub fn wait(&mut self) {
        // In place of the one that is taken.
        let taken = std::mem::replace(&mut self.curve, Series::Ready(Err(String::new())));
        self.curve = Series::Ready(match taken {
            Series::Ready(curve) => curve,
            Series::Coming(thread) => {
                thread.join().unwrap_or_else(|_| Err("not computed: its evaluation failed".into()))
            }
        });
    }
}

/// How a series is drawn.
struct Look<'a> {
    color: Color32,
    /// Seconds from the run's start.
    cursor: f64,
    /// The value read there, in the unit shown, NaN without one, and when it is of.
    read: [f64; 2],
    /// In the unit shown: the least and the greatest value allowed.
    limits: &'a [[f64; 2]],
    /// Where what is shown is not of the latest plan, seconds from the run's start.
    outdated: Vec<[f64; 2]>,
    /// The least span of values worth a scale: less is rounded away in every number shown.
    least: f64,
    marked: bool,
}

/// The values from the bottom to the top of a plot of `line`, with room over and under it.
fn scale(line: &[[f64; 2]], look: &Look) -> [f64; 2] {
    let now = Some(look.read[1]).filter(|y| y.is_finite()).unwrap_or_default();
    let [low, high] = Curve::extremes(line).unwrap_or([now; 2]);
    let (middle, half) = (f64::midpoint(low, high), (high - low) / 2.0);
    let half = (half * 1.15).max(look.least);
    [middle - half, middle + half]
}

/// Draws the axes of a plot in `rect` that shows `window` and the values from `low` to `high`, and its limits.
fn axes(painter: &egui::Painter, rect: Rect, window: &Window, [low, high]: [f64; 2], look: &Look) {
    let width = f64::from(rect.width());
    #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
    let x = |t: f64| rect.min.x + window.place(t, width) as f32;
    #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
    let y = |v: f64| rect.max.y - ((v - low) / (high - low)) as f32 * rect.height();
    let grid = Stroke::new(1.0, Color32::from_gray(48));
    painter.rect_filled(rect, 0.0, Color32::from_gray(18));
    let step = format::tick(110.0 / width * window.length);
    for t in window.ticks(step) {
        painter.vline(x(t), rect.y_range(), grid);
        let label = format!("T+{}", format::clock(t, step));
        let below = pos2(x(t), rect.max.y + 3.0);
        painter.text(below, Align2::CENTER_TOP, label, FontId::monospace(11.0), DIM);
    }
    let step = format::round_above((high - low) / f64::from(rect.height() / 20.0).max(1.0));
    let mut value = (low / step).ceil() * step;
    while value <= high {
        painter.hline(rect.x_range(), y(value), grid);
        // No minus on a zero.
        let label = format!("{:.*}", format::decimals(step), value + 0.0);
        let left = pos2(rect.min.x - 5.0, y(value));
        painter.text(left, Align2::RIGHT_CENTER, label, FontId::monospace(11.0), DIM);
        value += step;
    }
    for ends in &look.outdated {
        let [from, to] = ends.map(|t| x(t).clamp(rect.min.x, rect.max.x));
        if from < to {
            painter.rect_filled(rect.with_min_x(from).with_max_x(to), 0.0, super::OUTDATED);
            let at = pos2(from + 4.0, rect.max.y - 2.0);
            let font = FontId::proportional(11.0);
            painter.text(at, Align2::LEFT_BOTTOM, "outdated", font, super::CAUTION);
        }
    }
    // Where a constraint is not met.
    for [least, most] in look.limits {
        let band = |from: f64, to: f64| {
            let area = Rect::from_x_y_ranges(rect.x_range(), y(to)..=y(from)).intersect(rect);
            if area.is_positive() {
                painter.rect_filled(area, 0.0, WARNING.gamma_multiply(0.12));
            }
        };
        band(low, least.min(high));
        band(most.max(low), high);
    }
}

/// Writes `text` to the left of `corner`, on a plate: the line may pass there too.
fn remark(ui: &egui::Ui, corner: Pos2, text: String) {
    let galley = ui.painter().layout_no_wrap(text, FontId::proportional(12.0), TEXT);
    let place = Align2::RIGHT_TOP.anchor_size(corner, galley.size());
    let plate = place.expand2(vec2(3.0, 0.0));
    ui.painter().rect_filled(plate, 2.0, Color32::from_black_alpha(190));
    ui.painter().galley(place.min, galley, TEXT);
}

/// Draws `line`, which is what `window` shows of a series, in `rect`, and its axes beside it.
fn draw(
    ui: &mut egui::Ui,
    rect: Rect,
    window: &Window,
    line: &[[f64; 2]],
    look: &Look,
) -> egui::Response {
    let [low, high] = scale(line, look);
    axes(ui.painter(), rect, window, [low, high], look);
    let builder = egui::UiBuilder::new().max_rect(rect);
    ui.scope_builder(builder, |ui| {
        let plot = egui_plot::Plot::new("plot")
            .min_size(vec2(1.0, 1.0))
            .show_axes(false)
            .show_grid(false)
            .show_background(false)
            .show_crosshair(false)
            .show_x(false)
            .show_y(false)
            .allow_zoom(false)
            .allow_drag(false)
            .allow_scroll(false)
            .allow_boxed_zoom(false)
            .allow_double_click_reset(false)
            .sense(Sense::click_and_drag());
        plot.show(ui, |plot| {
            plot.set_plot_bounds_x(window.from..=window.from + window.length);
            plot.set_plot_bounds_y(low..=high);
            for (k, limit) in look.limits.iter().flatten().filter(|l| l.is_finite()).enumerate() {
                let line = HLine::new(format!("limit {k}"), *limit).color(TEXT);
                plot.hline(line.style(LineStyle::dashed_dense()).allow_hover(false));
            }
            // A value that is none leaves a gap.
            for part in line.split(|p| p[1].is_nan()).filter(|part| !part.is_empty()) {
                let points = || PlotPoints::from(part.to_vec());
                plot.line(Line::new("series", points()).color(look.color).allow_hover(false));
                if look.marked {
                    let dots = Points::new("samples", points()).color(look.color).radius(2.0);
                    plot.points(dots.allow_hover(false));
                }
            }
            plot.vline(VLine::new("cursor", look.cursor).color(Color32::WHITE).allow_hover(false));
            if look.read[1].is_finite() {
                let now = Points::new("now", PlotPoints::from(look.read)).color(Color32::WHITE);
                plot.points(now.radius(3.5).allow_hover(false));
            }
        })
        .response
    })
    .inner
}

impl Show {
    /// The spacecraft that `plot` is of: its own, or the one selected last.
    pub(super) fn plotted(&self, plot: &Plot) -> usize {
        plot.of.unwrap_or(self.craft)
    }

    pub(super) fn plot_title(&self, plot: &Plot) -> String {
        let quantity = plot.quantity.name(&self.run);
        let name = self.run.names.get(self.plotted(plot)).map_or("no spacecraft", String::as_str);
        let unit = plot.quantity.unit(&self.run).symbol;
        let unit = if unit.is_empty() { String::new() } else { format!(", {unit}") };
        format!("PLOT {quantity} of {name}{unit}")
    }

    /// The plot's settings; returns them when changed.
    pub(super) fn plot_bar(&self, ui: &mut egui::Ui, old: Plot) -> Option<Plot> {
        let mut plot = old;
        ui.checkbox(&mut plot.follows, "follow the timeline");
        let mut stays = plot.of.is_some();
        let name = self.run.names.get(self.plotted(&plot)).map_or("it", String::as_str);
        if ui.checkbox(&mut stays, format!("stay on {name}")).changed() {
            plot.of = stays.then_some(self.craft);
        }
        ui.menu_button("Quantity", |ui| {
            if let Some(quantity) = self.quantities(ui, self.plotted(&old)) {
                plot.quantity = quantity;
            }
        });
        (plot != old).then_some(plot)
    }

    /// Everything that can be plotted of spacecraft `id`, and why the rest cannot; returns the one chosen.
    pub(super) fn quantities(&self, ui: &mut egui::Ui, id: usize) -> Option<Quantity> {
        const ROW: f32 = 18.0;
        let all = if id < self.run.names.len() { Quantity::all(&self.run, id) } else { vec![] };
        let mut chosen = None;
        ui.set_min_width(340.0);
        let area = egui::ScrollArea::vertical().max_height(420.0);
        area.show_rows(ui, ROW, all.len(), |ui, range| {
            for quantity in &all[range] {
                let name = quantity.name(&self.run);
                match quantity.absent(&self.run, id) {
                    Some(why) => {
                        ui.label(RichText::new(format!("{name}: {why}")).color(DIM));
                    }
                    None if ui.button(name).clicked() => chosen = Some(*quantity),
                    None => {}
                }
            }
        });
        if chosen.is_some() {
            ui.close();
        }
        chosen
    }

    /// Draws `plot`, the panel `id`, and moves the cursor and the window by the pointer on it.
    pub(super) fn plot(&mut self, ui: &mut egui::Ui, id: TileId, plot: Plot) {
        let whole = ui.available_rect_before_wrap();
        let craft = self.plotted(&plot);
        // The same place as the timeline's, so that one moment is one vertical line where they have one width.
        let left = NAMES.min(whole.width() * 0.4);
        let rect = Rect::from_min_max(whole.min + vec2(left, 4.0), whole.max - vec2(RIGHT, FOOT));
        if rect.width() < 1.0 || rect.height() < 1.0 {
            return;
        }
        let Some(name) = self.run.names.get(craft) else {
            ui.label(format!("not computed: this run has no spacecraft {craft}"));
            return;
        };
        let name = name.clone();
        let mut window = if plot.follows {
            self.windows.remove(&id);
            self.window
        } else {
            *self.windows.entry(id).or_insert(self.window)
        };
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a width")]
        let columns = (rect.width() * ui.pixels_per_point()) as usize;
        let key = (craft, plot.quantity);
        let mut drawn = self.curves.remove(&key).unwrap_or_else(|| Drawn::new(&self.run, key));
        drawn.used = true;
        if matches!(&drawn.curve, Series::Coming(thread) if thread.is_finished()) {
            drawn.wait();
        }
        match &drawn.curve {
            Series::Coming(_) => {
                ui.label(format!("{}: being computed", plot.quantity.name(&self.run)));
                ui.ctx().request_repaint_after(Duration::from_millis(33));
            }
            Series::Ready(Err(why)) => {
                ui.label(format!("{}: {why}", plot.quantity.name(&self.run)));
            }
            Series::Ready(Ok(curve)) => {
                let kept = drawn.line.take().filter(|l| (l.0, l.1) == (window, columns));
                let line = kept.map_or_else(
                    || {
                        let range = (window.from, window.from + window.length);
                        reduce(&curve.x, &curve.y, range, columns.max(1))
                    },
                    |l| l.2,
                );
                let response = self.series(ui, rect, (&name, craft, &plot), &window, &line);
                drawn.line = Some((window, columns, line));
                self.point_at(ui, rect, &response, &window);
                navigate(ui, rect, &response, &mut window);
            }
        }
        self.curves.insert(key, drawn);
        if plot.follows {
            self.window = window;
        } else {
            self.windows.insert(id, window);
        }
    }

    /// Draws `line` and says what it is at the cursor and at its extremes.
    fn series(
        &self,
        ui: &mut egui::Ui,
        rect: Rect,
        (name, craft, plot): (&str, usize, &Plot),
        window: &Window,
        line: &[[f64; 2]],
    ) -> egui::Response {
        let (run, at, quantity) = (&self.run, self.playback.at, plot.quantity);
        let unit = quantity.unit(run);
        let value = quantity.value(run, craft, at, &run.at(at));
        let limits = quantity.limits(run, craft);
        let shown: Vec<_> = limits.iter().map(|l| [l.1 / unit.per, l.2 / unit.per]).collect();
        let samples = line.len().saturating_sub(1).max(1) as f64;
        let look = Look {
            color: craft_color(craft),
            cursor: self.seconds(at),
            read: [
                self.seconds(quantity.valued(run, at)),
                value.as_ref().map_or(f64::NAN, |value| value / unit.per),
            ],
            limits: &shown,
            outdated: run
                .spans
                .iter()
                .filter(|span| span.state == State::Outdated)
                .map(|span| [span.ends.0, span.ends.1].map(|at| self.seconds(at)))
                .collect(),
            #[expect(
                clippy::cast_possible_truncation,
                clippy::cast_possible_wrap,
                reason = "a few"
            )]
            least: 2.0 * 10_f64.powi(-(unit.decimals as i32)),
            marked: f64::from(rect.width()) / samples > APART,
        };
        let response = draw(ui, rect, window, line, &look);
        response.widget_info(|| {
            let label = format!("plot of {} of {name}", quantity.name(run));
            egui::WidgetInfo::slider(true, self.seconds(at), label)
        });

        let place = Rect::from_min_max(
            pos2(ui.max_rect().min.x, rect.min.y),
            pos2(rect.min.x - LABELS, ui.max_rect().max.y),
        );
        let within = |y: f64| y * unit.per;
        ui.scope_builder(egui::UiBuilder::new().max_rect(place), |ui| {
            ui.spacing_mut().item_spacing.y = 1.0;
            let mut row = |text: RichText| ui.add(egui::Label::new(text).truncate());
            let now = value.map_or_else(|why| why, |value| unit.with(value));
            row(RichText::new(now).monospace().color(Color32::WHITE));
            row(RichText::new(quantity.says(run, at)));
            // Not of the neighbours outside, which only lead the line to the edges.
            let inside = |t: f64| t >= window.from && t <= window.from + window.length;
            let seen: Vec<_> = line.iter().copied().filter(|p| inside(p[0])).collect();
            if let Some([least, most]) = Curve::extremes(&seen) {
                // The least first: a low plot has no room for both, and a margin is broken by it.
                row(RichText::new(format!("least {}", unit.show(within(least)))).color(DIM));
                row(RichText::new(format!("most {}", unit.show(within(most)))).color(DIM));
            }
        });
        // Of a margin the note says it.
        let limits = limits.into_iter().filter(|_| quantity.owner(run).is_none());
        let limits = limits.map(|(name, a, b)| format!("limit {name}: {}", band(unit, a, b)));
        let notes = quantity.note(run, craft).map(str::to_owned);
        for (k, text) in limits.chain(notes).enumerate() {
            remark(ui, rect.right_top() + vec2(-6.0, 4.0 + 15.0 * k as f32), text);
        }
        response
    }

    /// Moves the cursor to where the pointer is pressed on a plot in `rect`.
    fn point_at(&mut self, ui: &egui::Ui, rect: Rect, response: &egui::Response, window: &Window) {
        if let Some(pointer) = response.interact_pointer_pos()
            && (response.clicked_by(PointerButton::Primary)
                || response.is_pointer_button_down_on() && ui.input(|i| i.pointer.primary_down()))
        {
            let at = self.epoch_under(rect, window, pointer.x);
            self.playback.seek(at);
        }
    }
}

#[cfg(test)]
#[path = "../../tests/common/cost.rs"]
mod cost;

#[cfg(test)]
mod tests {
    use super::cost::cost;
    use super::*;
    use egui_kittest::Harness;

    /// A series, what is shown of it, and the extremes last drawn.
    type State = (Curve, Window, Option<[f64; 2]>);

    #[test]
    fn a_plot_of_a_million_points_is_panned_in_time_and_keeps_its_extremes() {
        // Half of a frame at 60 Hz, as there are two plots and more beside them; the best of thirty in CPU time of this
        // thread, which lays all of it out.
        const BUDGET: Duration = Duration::from_micros(8_333);
        let x: Vec<f64> = (0..1_000_000).map(f64::from).collect();
        let mut y: Vec<f64> = x.iter().map(|x| (x * 1e-4).sin()).collect();
        (y[500_123], y[500_777]) = (7.0, -9.0);
        let curve = Curve { x, y };
        let mut window = Window::new(999_999.0);
        window.zoom(0.9, 500_000.0);
        let state = (curve, window, None);
        let mut harness = Harness::builder().with_size(vec2(1800.0, 200.0)).build_ui_state(
            |ui, (curve, window, seen): &mut State| {
                let rect = ui.max_rect().shrink2(vec2(60.0, 20.0));
                let range = (window.from, window.from + window.length);
                let line = reduce(&curve.x, &curve.y, range, 1700);
                *seen = Curve::extremes(&line);
                let look = Look {
                    color: TEXT,
                    cursor: 500_000.0,
                    read: [500_000.0, 0.0],
                    limits: &[],
                    outdated: vec![],
                    least: 1e-3,
                    marked: false,
                };
                draw(ui, rect, window, &line, &look);
            },
            state,
        );
        let took = (0..30).map(|_| {
            harness.state_mut().1.pan(500.0);
            let took = cost(|| harness.step());
            assert_eq!(harness.state().2, Some([-9.0, 7.0]));
            took
        });
        let best = took.min().expect("thirty");
        println!("a plot of 1e6 points in {best:?}");
        assert!(best < BUDGET, "{best:?}");
    }

    #[test]
    fn a_constant_has_a_scale_and_a_series_has_room_about_it() {
        let look = Look {
            color: TEXT,
            cursor: 0.0,
            read: [0.0, 5.0],
            limits: &[],
            outdated: vec![],
            least: 0.002,
            marked: false,
        };
        assert_eq!(scale(&[[0.0, 5.0], [1.0, 5.0]], &look), [4.998, 5.002]);
        assert_eq!(scale(&[], &look), [4.998, 5.002]);
        let [low, high] = scale(&[[0.0, 0.0], [1.0, 10.0]], &look);
        assert!((low + 0.75).abs() < 1e-12 && (high - 10.75).abs() < 1e-12);
    }
}
