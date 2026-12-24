//! The timeline and the clock's controls.
use eframe::egui;
use egui::{Align2, Color32, FontId, Rect, Sense, Stroke, pos2, vec2};
use hifitime::Unit;

use super::{Command, Show, TEXT};
use crate::format;

impl Show {
    /// Draws them, moves the cursor by the pointer, and returns the command of a button pressed.
    pub(super) fn timeline(&mut self, ui: &mut egui::Ui) -> Option<Command> {
        let (start, end) = self.playback.span;
        let total = self.seconds(end);
        let mut asked = None;
        ui.horizontal_wrapped(|ui| {
            ui.strong("TIMELINE");
            ui.monospace(format!("{:.3} s of {total:.3} s", self.seconds(self.playback.at)));
            ui.separator();
            let play = if self.playback.playing { "Pause" } else { "Play" };
            for (name, key, command) in [
                (play, "Space", Command::PlayPause),
                ("Reverse", "J", Command::Reverse),
                ("Slower", "K", Command::Slower(10.0)),
                ("Faster", "L", Command::Faster(10.0)),
                ("Sample back", ",", Command::Back),
                ("Sample on", ".", Command::Forward),
                ("Next focus", "F", Command::Follow),
            ] {
                if ui.button(format!("{name} [{key}]")).clicked() {
                    asked = Some(command);
                }
            }
            ui.label("Shift with K or L: 2x   Right drag: orbit   Wheel: zoom");
        });

        let (rect, response) =
            ui.allocate_exact_size(vec2(ui.available_width(), 46.0), Sense::click_and_drag());
        response.widget_info(|| {
            egui::WidgetInfo::slider(true, self.seconds(self.playback.at), "timeline")
        });
        // Room for half a label at each end.
        let bar = Rect::from_min_max(
            rect.min + vec2(40.0, 10.0),
            pos2(rect.max.x - 40.0, rect.min.y + 24.0),
        );
        if let Some(pointer) = response.interact_pointer_pos() {
            let share = f64::from((pointer.x - bar.min.x) / bar.width()).clamp(0.0, 1.0);
            // The end itself, not the end as `f64` seconds.
            self.playback.seek(if share < 1.0 {
                start + share * total * Unit::Second
            } else {
                end
            });
        }

        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let x = |seconds: f64| bar.min.x + (seconds / total) as f32 * bar.width();
        let painter = ui.painter_at(rect);
        let now = x(self.seconds(self.playback.at));
        painter.rect_filled(bar, 0.0, Color32::from_gray(75));
        painter.rect_filled(bar.with_max_x(now), 0.0, Color32::from_gray(135));
        let step = format::tick(100.0 / f64::from(bar.width().max(1.0)) * total);
        let ticks = (0_u32..).map(|k| f64::from(k) * step).take_while(|t| *t <= total);
        for t in ticks {
            painter.vline(x(t), bar.max.y..=bar.max.y + 4.0, Stroke::new(1.0, TEXT));
            let label = format!("T+{}", format::clock(t, step));
            let below = pos2(x(t), bar.max.y + 5.0);
            painter.text(below, Align2::CENTER_TOP, label, FontId::monospace(12.0), TEXT);
        }
        painter.vline(now, rect.min.y + 2.0..=bar.max.y + 4.0, Stroke::new(2.0, Color32::WHITE));
        let head = [vec2(-5.0, 0.0), vec2(5.0, 0.0), vec2(0.0, 7.0)];
        let head = head.map(|corner| pos2(now, rect.min.y + 1.0) + corner).to_vec();
        painter.add(egui::Shape::convex_polygon(head, Color32::WHITE, Stroke::NONE));
        asked
    }
}
