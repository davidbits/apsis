//! The space viewport: the scene, its markers and labels, and the pointer on it.
use eframe::egui_wgpu::Callback;
use eframe::{egui, emath::GuiRounding as _};
use egui::{Align2, Color32, FontId, PointerButton, Pos2, Rect, Sense, Stroke, pos2, vec2};
use nalgebra::Vector3;

use super::render::Shot;
use super::{Show, TEXT, craft_color};
use crate::{body::Pose, camera::Focus, format, interpolate::Drawn, track, view::Eye};

/// Of the eye for one point the pointer is dragged, rad.
const TURN: f64 = 0.005;
/// Of the logarithm of the distance for one point the wheel scrolls.
const ZOOM: f64 = 0.003;
/// A body of a smaller radius on the screen, px, gets a marker.
const SMALL: f64 = 3.0;

/// The labels of a frame, each below those it would cover.
struct Labels<'a> {
    painter: &'a egui::Painter,
    taken: Vec<Rect>,
}

impl Labels<'_> {
    fn add(&mut self, at: Pos2, text: String, color: Color32) {
        let galley = self.painter.layout_no_wrap(text, FontId::proportional(13.0), color);
        let mut area = Rect::from_min_size(at + vec2(9.0, -8.0 - galley.size().y), galley.size());
        while let Some(over) = self.taken.iter().find(|t| t.intersects(area)) {
            area = area.translate(vec2(0.0, over.max.y + 0.5 - area.min.y));
        }
        self.painter.rect_filled(area.expand(2.0), 2.0, Color32::from_black_alpha(160));
        self.painter.galley(area.min, galley, color);
        self.taken.push(area);
    }
}

impl Show {
    pub(super) fn space(&mut self, ui: &mut egui::Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::drag());
        response
            .widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, true, "space viewport"));
        // egui gives a drag to the widget it began on, and hovering to the one on top.
        if response.dragged_by(PointerButton::Secondary) {
            let by = response.drag_delta();
            self.camera.orbit(-f64::from(by.x) * TURN, f64::from(by.y) * TURN);
        }
        if response.hovered() {
            let scrolled = f64::from(ui.input(|i| i.smooth_scroll_delta().y));
            self.camera.zoom((-scrolled * ZOOM).exp(), self.radius());
        }
        // On whole pixels, as the scene is copied pixel for pixel.
        let rect = rect.round_to_pixels(ui.pixels_per_point());
        let scale = f64::from(ui.pixels_per_point());
        let size = [rect.width(), rect.height()].map(|x| (f64::from(x) * scale).round());
        if size[0] < 1.0 || size[1] < 1.0 {
            return;
        }

        let (run, at) = (&self.run, self.playback.at);
        let (craft, pose) = (run.at(at), run.body.at(at));
        let focus = match self.camera.focus {
            Focus::Body => Vector3::zeros(),
            Focus::Craft(id) => craft[id].position,
        };
        let eye = self.camera.eye(&focus, self.radius(), size);
        let lines = track::lines(run, &self.tracks, &eye, at);
        let colors: Vec<_> = (0..craft.len()).map(craft_color).collect();
        let shot = Shot::new(&eye, &run.body, &pose, &lines, &colors);
        let painter = ui.painter_at(rect);
        painter.add(Callback::new_paint_callback(rect, shot));
        self.mark(&painter, scale, (&eye, &pose), &craft);
        let caption = self.caption(&painter, scale, &eye, &(eye.position - focus));
        response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, true, &caption));
    }

    /// Markers and names, of constant size.
    fn mark(
        &self,
        painter: &egui::Painter,
        scale: f64,
        (eye, pose): (&Eye, &Pose),
        craft: &[Drawn],
    ) {
        let (run, rect) = (&self.run, painter.clip_rect());
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let place = |p| {
            let [x, y] = eye.project(p)?.map(|x| (x / scale) as f32);
            Some(rect.min + vec2(x, y)).filter(|at| rect.contains(*at))
        };
        let mut labels = Labels { painter, taken: vec![] };
        for (id, drawn) in craft.iter().enumerate() {
            let Some(at) = place(&drawn.position) else { continue };
            let color = craft_color(id);
            // A scenario gives a spacecraft no shape.
            painter.circle_stroke(at, 6.0, Stroke::new(3.5, Color32::BLACK));
            painter.circle_stroke(at, 6.0, Stroke::new(1.5, color));
            let mut name = run.names[id].clone();
            if run.body.hides(pose, &eye.position, &drawn.position) {
                name = format!("{name} (behind {})", run.body.name);
            } else {
                painter.circle_filled(at, 2.5, Color32::WHITE);
            }
            labels.add(at, name, color);
        }
        if self.radius() * eye.focal() < SMALL * scale * eye.position.norm()
            && let Some(at) = place(&Vector3::zeros())
        {
            painter.circle_stroke(at, 4.0, Stroke::new(1.5, TEXT));
            labels.add(at, run.body.name.clone(), TEXT);
        }
    }

    /// Says what is looked at, in which axes, at which scale and from where: `from` the focus to the eye, m.
    fn caption(
        &self,
        painter: &egui::Painter,
        scale: f64,
        eye: &Eye,
        from: &Vector3<f64>,
    ) -> String {
        let distance = from.norm();
        let (rect, font) = (painter.clip_rect(), FontId::proportional(13.0));
        let axes = match self.run.frame.orientation {
            1 => "J2000 axes".to_owned(),
            3000 => "Earth-fixed ITRF93 axes".to_owned(),
            id => format!("axes of NAIF frame {id}"),
        };
        let caption = format!(
            "{}  |  {}-centred, {axes}  |  true scale  |  seen from {}, yaw {:.1}\u{b0}, pitch {:.1}\u{b0}",
            self.focus_name(),
            self.run.body.name,
            format::distance(distance),
            from.y.atan2(from.x).to_degrees(),
            (from.z / distance).asin().to_degrees()
        );
        painter.text(rect.min + vec2(10.0, 8.0), Align2::LEFT_TOP, &caption, font.clone(), TEXT);

        // A length across the view at the focus.
        let meters_per_point = distance / eye.focal() * scale;
        let length = format::round_below(meters_per_point * 160.0);
        #[expect(clippy::cast_possible_truncation, reason = "at most 160")]
        let width = (length / meters_per_point) as f32;
        let from = pos2(rect.min.x + 12.0, rect.max.y - 14.0);
        let stroke = Stroke::new(1.5, TEXT);
        painter.hline(from.x..=from.x + width, from.y, stroke);
        for x in [from.x, from.x + width] {
            painter.vline(x, from.y - 5.0..=from.y + 1.0, stroke);
        }
        let text = format!("{} at {}", format::length(length), self.focus_name());
        painter.text(from + vec2(0.0, -8.0), Align2::LEFT_BOTTOM, text, font, TEXT);
        caption
    }
}
