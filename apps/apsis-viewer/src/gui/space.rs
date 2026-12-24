//! The space viewport: the scene, its markers and labels, and the pointer on it.
use eframe::egui_wgpu::Callback;
use eframe::{egui, emath::GuiRounding as _};
use egui::{Align2, Color32, FontId, PointerButton, Pos2, Rect, Sense, Shape, Stroke, pos2, vec2};
use hifitime::Unit;
use nalgebra::Vector3;
use std::collections::{HashMap, hash_map::Entry};

use super::render::Shot;
use super::timeline::{event_color, glyph};
use super::{Show, TEXT, craft_color};
use crate::labels::{Area, PLATE, Wanted};
use crate::objects::Object;
use crate::view::{Eye, pick_sphere};
use crate::{body::Pose, camera::Focus, format, interpolate::Drawn, track};

/// Of the eye for one point the pointer is dragged, rad.
const TURN: f64 = 0.005;
/// Of the logarithm of the distance for one point the wheel scrolls.
const ZOOM: f64 = 0.003;
/// A body of a smaller radius on the screen, px, gets a marker.
const SMALL: f64 = 3.0;

/// How near to a marker a click is on it, points.
const REACH: f64 = 14.0;
/// This many events nearest to the cursor in time are named.
const NAMED: usize = 3;
/// From a spacecraft's marker to its arrowhead's middle, points.
const HEAD: f32 = 17.0;

/// Events nearer to each other than this share a marker, points.
const CROWD: f32 = 7.0;

/// What a label in the scene names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(super) enum Name {
    Craft(usize),
    Body,
    /// By its place in the run's marks.
    Mark(usize),
}

/// A name wanted in the scene.
struct Named {
    key: Name,
    /// The lower, the sooner it is written.
    rank: u8,
    at: Pos2,
    text: String,
    color: Color32,
}

/// The marker of a spacecraft, `at` a place and on its way; a scenario gives it no shape.
fn mark_craft(
    painter: &egui::Painter,
    (at, way): (Pos2, Option<egui::Vec2>),
    color: Color32,
    (selected, behind): (bool, bool),
) {
    painter.circle_stroke(at, 6.0, Stroke::new(3.5, Color32::BLACK));
    painter.circle_stroke(at, 6.0, Stroke::new(1.5, color));
    if selected {
        let frame = Rect::from_center_size(at, vec2(17.0, 17.0));
        let line = Stroke::new(1.0, Color32::WHITE);
        painter.rect_stroke(frame, 0.0, line, egui::StrokeKind::Middle);
    }
    if let Some(along) = way {
        let across = along.rot90();
        let head = [along * 25.0, along * 10.0 + across * 5.0, along * 10.0 - across * 5.0];
        let head = head.map(|corner| at + corner).to_vec();
        painter.add(Shape::convex_polygon(head, color, Stroke::new(1.0, Color32::BLACK)));
    }
    if !behind {
        painter.circle_filled(at, 2.5, Color32::WHITE);
    }
}

impl Show {
    pub(super) fn space(&mut self, ui: &mut egui::Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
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
        let caption = self.caption(&painter, scale, &eye, &(eye.position - focus));
        response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, true, &caption));
        self.mark(&painter, scale, (&eye, &pose), &craft);
        if let Some(pointer) = response.interact_pointer_pos().filter(|_| response.clicked()) {
            let from = pointer - rect.min;
            let pixel = [from.x, from.y].map(|x| f64::from(x) * scale);
            self.pick(&eye, pixel, scale, &craft);
        }
    }

    /// Selects what is drawn at `pixel`: the spacecraft whose marker is nearest, else the body.
    fn pick(&mut self, eye: &Eye, pixel: [f64; 2], scale: f64, craft: &[Drawn]) {
        let off = |p: &Vector3<f64>| {
            let [x, y] = eye.project(p)?;
            Some((x - pixel[0]).hypot(y - pixel[1])).filter(|off| *off <= REACH * scale)
        };
        let near = craft.iter().enumerate().filter_map(|(id, c)| Some((id, off(&c.position)?)));
        let ray = eye.ray(pixel);
        let on_body = || {
            let centre = Vector3::zeros();
            off(&centre).is_some()
                || pick_sphere(&eye.position, &ray, &centre, self.radius()).is_some()
        };
        if let Some((id, _)) = near.min_by(|a, b| a.1.total_cmp(&b.1)) {
            self.select(Object::Craft(id));
        } else if on_body() {
            self.select(Object::Body);
        }
    }

    /// Markers and names, of constant size.
    fn mark(
        &mut self,
        painter: &egui::Painter,
        scale: f64,
        (eye, pose): (&Eye, &Pose),
        craft: &[Drawn],
    ) {
        let (run, rect) = (&self.run, painter.clip_rect());
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let place = |p: &Vector3<f64>| {
            let [x, y] = eye.project(p)?.map(|x| (x / scale) as f32);
            Some(rect.min + vec2(x, y)).filter(|at| rect.contains(*at))
        };
        let hidden = |p: &Vector3<f64>| run.body.hides(pose, &eye.position, p);
        // Where each spacecraft's marker is and which way it goes, unless that is along the line of sight.
        let places: Vec<_> = craft
            .iter()
            .map(|drawn| {
                let at = place(&drawn.position)?;
                let reach = (drawn.position - eye.position).norm() * 1e-3;
                let ahead = drawn.position + drawn.velocity.normalize() * reach;
                let way = place(&ahead).map(|to| to - at).filter(|way| way.length() > 0.2);
                Some((at, way.map(egui::Vec2::normalized)))
            })
            .collect();
        let marks = self.marks_in_sight(place, hidden);
        let mut names = self.mark_events(painter, &marks, &places);
        // Markers that stay clear.
        let mut taken = vec![];
        for (id, (drawn, place)) in craft.iter().zip(&places).enumerate() {
            let Some((at, way)) = *place else { continue };
            let selected = self.selected.craft() == Some(id);
            for at in [Some(at), way.map(|way| at + way * HEAD)].into_iter().flatten() {
                taken.push([at.x - 5.0, at.y - 5.0, at.x + 5.0, at.y + 5.0]);
            }
            let color = craft_color(id);
            let behind = hidden(&drawn.position);
            mark_craft(painter, (at, way), color, (selected, behind));
            let mut name = run.names[id].clone();
            if behind {
                name = format!("{name} (behind {})", run.body.name);
            }
            let rank = u8::from(!selected && self.camera.focus != Focus::Craft(id));
            names.push(Named { key: Name::Craft(id), rank, at, text: name, color });
        }
        if self.radius() * eye.focal() < SMALL * scale * eye.position.norm()
            && let Some(at) = place(&Vector3::zeros())
        {
            painter.circle_stroke(at, 4.0, Stroke::new(1.5, TEXT));
            let text = run.body.name.clone();
            names.push(Named { key: Name::Body, rank: 1, at, text, color: TEXT });
        }

        self.write(painter, names, taken);
    }

    /// The markers of the events `marks`, but for one that would hide a spacecraft at `places` or be taken for its
    /// arrowhead. Returns the names of those nearest to the cursor in time.
    fn mark_events(
        &self,
        painter: &egui::Painter,
        marks: &[(usize, Pos2, usize)],
        places: &[Option<(Pos2, Option<egui::Vec2>)>],
    ) -> Vec<Named> {
        let (events, now) = (&self.run.events, self.playback.at);
        let over = |at: Pos2| {
            places.iter().flatten().any(|(craft, way)| {
                at.distance(*craft) < 12.0
                    || way.is_some_and(|way| at.distance(*craft + way * HEAD) < 13.0)
            })
        };
        let mut nearest: Vec<_> = marks.iter().map(|(k, ..)| *k).collect();
        nearest.sort_by_key(|k| (events.marks[*k].at - now).abs());
        nearest.truncate(NAMED);
        let mut names = vec![];
        for &(k, at, count) in marks {
            let mark = &events.marks[k];
            let event = &events.all[mark.event];
            let here = mark.at == now;
            let clear = !over(at);
            if clear {
                painter.circle_filled(at, 7.0, Color32::from_black_alpha(170));
                painter.add(glyph(event, mark.edge, at));
            }
            let named = here || clear && nearest.contains(&k);
            if !named {
                continue;
            }
            let mut text = events.name(mark.event, mark.edge);
            if count > 1 {
                text = format!("{text} and {} more", count - 1);
            }
            let (key, rank, color) = (Name::Mark(k), if here { 2 } else { 3 }, event_color(event));
            names.push(Named { key, rank, at, text, color });
        }
        names
    }

    /// Writes the names that have room beside what is `taken`.
    fn write(&mut self, painter: &egui::Painter, names: Vec<Named>, mut taken: Vec<Area>) {
        let rect = painter.clip_rect();
        // The caption and the scale.
        taken.push([rect.min.x, rect.min.y, rect.max.x, rect.min.y + 26.0]);
        taken.push([rect.min.x, rect.max.y - 40.0, rect.min.x + 200.0, rect.max.y]);
        let (wanted, galleys): (Vec<_>, Vec<_>) = names
            .into_iter()
            .map(|Named { key, rank, at, text, color }| {
                let galley = painter.layout_no_wrap(text, FontId::proportional(13.0), color);
                (Wanted { key, rank, at: at.into(), size: galley.size().into() }, (galley, color))
            })
            .unzip();
        let view = [rect.min.x, rect.min.y, rect.max.x, rect.max.y];
        let places = self.labels.place(&wanted, view, taken);
        for (area, (galley, color)) in places.into_iter().zip(galleys) {
            let Some([left, top, right, bottom]) = area else { continue };
            let area = Rect::from_min_max(pos2(left, top), pos2(right, bottom));
            painter.rect_filled(area.expand(PLATE), 2.0, Color32::from_black_alpha(160));
            painter.galley(area.min, galley, color);
        }
    }

    /// The events with a marker: those in the timeline's window, no more than a revolution from the cursor, that are not
    /// hidden, crowded ones as one, each with its place on the screen and its count.
    fn marks_in_sight(
        &self,
        place: impl Fn(&Vector3<f64>) -> Option<Pos2>,
        hidden: impl Fn(&Vector3<f64>) -> bool,
    ) -> Vec<(usize, Pos2, usize)> {
        let (marks, now) = (&self.run.events.marks, self.playback.at);
        let near: Vec<_> = self.tracks.iter().map(|t| t.revolution(now)).collect();
        let start = self.playback.span.0;
        let [first, last] = [self.window.from, self.window.from + self.window.length]
            .map(|s| start + s * Unit::Second);
        let from = near.iter().map(|n| n[0]).min().unwrap_or(now).max(first);
        let to = near.iter().map(|n| n[1]).max().unwrap_or(now).min(last);
        let first = marks.partition_point(|m| m.at < from);
        let mut cells = HashMap::<[i32; 2], usize>::new();
        let mut seen = Vec::<(usize, Pos2, usize)>::new();
        for (k, mark) in marks.iter().enumerate().skip(first).take_while(|(_, m)| m.at <= to) {
            let [from, to] = near[self.run.events.all[mark.event].craft];
            if mark.at < from || mark.at > to {
                continue;
            }
            let Some(at) = place(&mark.place) else { continue };
            #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
            let cell = [at.x, at.y].map(|x| (x / CROWD).floor() as i32);
            match cells.entry(cell) {
                Entry::Occupied(shown) => {
                    let shown = &mut seen[*shown.get()];
                    shown.2 += 1;
                    // The one at the cursor stands for the others.
                    if mark.at == now && marks[shown.0].at != now {
                        shown.0 = k;
                    }
                }
                Entry::Vacant(free) if !hidden(&mark.place) => {
                    free.insert(seen.len());
                    seen.push((k, at, 1));
                }
                Entry::Vacant(_) => {}
            }
        }
        seen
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
        let caption = format!(
            "{}  |  selected: {}  |  {}-centred, {}  |  true scale  |  seen from {}, yaw {:.1}\u{b0}, pitch {:.1}\u{b0}",
            self.focus_name(),
            self.objects.name(self.selected),
            self.run.body.name,
            self.run.axes(),
            format::distance(distance),
            from.y.atan2(from.x).to_degrees(),
            (from.z / distance).asin().to_degrees()
        );
        let mut job = egui::text::LayoutJob::simple_singleline(caption.clone(), font.clone(), TEXT);
        job.wrap = egui::text::TextWrapping::truncate_at_width(rect.width() - 20.0);
        painter.galley(rect.min + vec2(10.0, 8.0), painter.layout_job(job), TEXT);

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
