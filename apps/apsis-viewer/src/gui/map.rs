//! The ground map: the body's chart with the ground tracks, the stations' footprints and the night (ADR 0059 item 8).
use eframe::egui;
use egui::{
    Align2, Color32, ColorImage, FontId, Mesh, Pos2, Rect, Sense, Shape, Stroke, pos2, vec2,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use apsis_core::access::Station;
use apsis_core::frame::geodetic;
use apsis_io::scenario::DetectorKind;
use nalgebra::Vector3;

use super::space::{self, Name, Named, REACH, SIGHT, STATIONS};
use super::{DIM, Show, TEXT, craft_color, render};
use crate::frame::Frame;
use crate::ground::{Spot, footprint, terminator, unrolled};
use crate::labels::Labels;
use crate::objects::Object;
use crate::overlay::Now;
use crate::quantity::KM;
use crate::track::{Seen, Track};

/// Of the chart as a texture: what every device can hold.
const TEXTURE: [u32; 2] = [2048, 1024];
/// Night columns.
const COLUMNS: u32 = 180;
/// Of the caption on one line, points, and how high a line is.
const CAPTION: [f32; 2] = [1300.0, 16.0];
/// Around the chart, points: beside the caption over it and for the degrees beside and under it.
const TOP: f32 = 12.0;
const SIDE: f32 = 40.0;
const FOOT: f32 = 20.0;

/// What the ground map keeps from frame to frame.
#[derive(Default)]
pub(super) struct Chart {
    /// The colour map; `None` without one, of which the status strip tells.
    texture: Option<egui::TextureHandle>,
    /// Each spacecraft's ground track, by id, along seconds from the run's start.
    tracks: Vec<Vec<Vec<Spot>>>,
    labels: Labels<Name>,
}

/// A chart in a place on the screen.
#[derive(Clone, Copy)]
struct Place(Rect);

impl Place {
    /// The greatest chart, twice as wide as high, in `room`.
    fn new(room: Rect) -> Self {
        let height = room.height().min(room.width() / 2.0);
        Self(Rect::from_center_size(room.center(), vec2(2.0 * height, height)))
    }

    #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
    fn at(self, [longitude, latitude]: [f64; 2]) -> Pos2 {
        let share = vec2((longitude / TAU) as f32 + 0.5, 0.5 - (latitude / PI) as f32);
        self.0.min + share * self.0.size()
    }

    /// Draws `spots`, without those that are on the one before.
    fn line<'a>(
        self,
        painter: &egui::Painter,
        spots: impl IntoIterator<Item = &'a Spot>,
        stroke: Stroke,
    ) {
        let mut points = Vec::<Pos2>::new();
        let mut last = None;
        for spot in spots {
            let at = self.at(spot.place);
            last = Some(at);
            if points.last().is_none_or(|p| p.distance(at) > 0.5) {
                points.push(at);
            }
        }
        points.extend(last);
        painter.add(Shape::line(points, stroke));
    }
}

/// `45.0000° N, 7.5000° E`.
fn coordinates([longitude, latitude]: [f64; 2]) -> String {
    let side = |x: f64, names: [&str; 2]| {
        format!("{:.4}\u{b0} {}", x.abs().to_degrees(), names[usize::from(x < 0.0)])
    };
    format!("{}, {}", side(latitude, ["N", "S"]), side(longitude, ["E", "W"]))
}

impl Show {
    /// The run's stations, by detector, with their names.
    pub(super) fn stations(&self) -> impl Iterator<Item = (usize, &str, &Station)> {
        let detectors = self.run.physics.detectors.iter().enumerate();
        detectors.filter_map(|(k, term)| match &term.kind {
            DetectorKind::Access(station) => Some((k, term.name.as_str(), station)),
            _ => None,
        })
    }

    /// Draws the map and selects what is clicked on it.
    pub(super) fn map(&mut self, ui: &mut egui::Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click());
        let painter = ui.painter_at(rect);
        if let Some(why) = Frame::Fixed.absent(&self.run) {
            let text = format!("ground map: {why}");
            space::caption(&painter, text.clone(), 3);
            response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Label, true, &text));
            return;
        }
        let rows =
            (1..5).find(|rows| *rows as f32 * (rect.width() - 20.0) >= CAPTION[0]).unwrap_or(5);
        let over = vec2(SIDE, TOP + rows as f32 * CAPTION[1]);
        let place = Place::new(Rect::from_min_max(rect.min + over, rect.max - vec2(14.0, FOOT)));
        if !place.0.is_positive() {
            return;
        }
        let mut chart = std::mem::take(&mut self.chart);
        let seen = self.seen(Frame::Fixed);
        if chart.tracks.is_empty() {
            let start = self.playback.span.0;
            let along = |track: &Track| {
                unrolled(track.places().map(|(at, p)| ((at - start).to_seconds(), p)))
            };
            chart.tracks = seen.tracks.iter().map(along).collect();
            chart.texture = self.texture(ui);
        }
        self.ground(ui, &painter, place, chart.texture.as_ref());
        let world = self.run.at(self.playback.at);
        let now = Now::new(&self.run, Frame::Fixed, self.playback.at, &world);
        let craft: Vec<_> = world.iter().map(|d| now.axes.point(&d.position)).collect();
        self.ground_tracks(&painter, place, (&seen, &chart.tracks), &craft);
        let footprints = self.footprints(&painter, place, &craft);

        let below = geodetic(&craft[self.craft]);
        let name = &self.run.names[self.craft];
        let text = format!(
            "{name} over {}, {} up  |  ground map of {}, equirectangular, WGS 84 geodetic  |  {footprints}  |  dark: \
             the Sun's centre is under the horizon",
            coordinates([below.longitude, below.latitude]),
            KM.with(below.height),
            self.run.body.name,
        );
        response.widget_info(|| {
            egui::WidgetInfo::labeled(egui::Role::Image, true, format!("ground map: {text}"))
        });
        space::caption(&painter, text, rows);
        let spots = self.ground_marks(&painter, place, &craft, &mut chart.labels);
        self.chart = chart;
        if let Some(pointer) = response.interact_pointer_pos().filter(|_| response.clicked()) {
            let near = spots.into_iter().map(|(object, at)| (object, at.distance(pointer)));
            let near = near.filter(|(_, off)| f64::from(*off) <= REACH);
            let nearest = near.min_by(|a, b| a.1.total_cmp(&b.1));
            let on_chart = place.0.contains(pointer).then_some(Object::Body);
            if let Some(object) = nearest.map(|(object, _)| object).or(on_chart) {
                self.select(object);
            }
        }
    }

    /// The body's colour map.
    fn texture(&self, ui: &egui::Ui) -> Option<egui::TextureHandle> {
        let pixels = render::decode(self.run.body.map.as_deref().ok()?).ok()?;
        let [width, height] = TEXTURE;
        let filter = image::imageops::FilterType::Triangle;
        let pixels = image::imageops::resize(&pixels, width, height, filter);
        let size = TEXTURE.map(|side| side as usize);
        let image = ColorImage::from_rgba_unmultiplied(size, &pixels);
        Some(ui.ctx().load_texture("chart", image, egui::TextureOptions::LINEAR))
    }

    /// The chart itself, its degrees and the night.
    fn ground(
        &self,
        ui: &egui::Ui,
        painter: &egui::Painter,
        place: Place,
        texture: Option<&egui::TextureHandle>,
    ) {
        let rect = place.0;
        match texture {
            Some(texture) => {
                let whole = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
                painter.image(texture.id(), rect, whole, Color32::from_gray(170));
            }
            None => {
                painter.rect_filled(rect, 0.0, Color32::from_rgb(30, 38, 50));
            }
        }
        if let Some(sun) = self.run.body.at(self.playback.at).sun {
            let world = self.run.at(self.playback.at);
            let sun =
                Now::new(&self.run, Frame::Fixed, self.playback.at, &world).axes.direction(&sun);
            night(painter, place, &sun);
        } else {
            let text = "day and night: not computed: no ephemeris";
            let at = rect.right_bottom() - vec2(6.0, 4.0);
            painter.text(at, Align2::RIGHT_BOTTOM, text, FontId::proportional(12.0), TEXT);
        }
        let grid = Stroke::new(1.0, Color32::from_white_alpha(28));
        let font = FontId::proportional(11.0);
        let apart = if rect.width() < 500.0 { 60 } else { 30 };
        for degrees in (-180_i32..=180).step_by(apart) {
            let x = place.at([f64::from(degrees).to_radians(), 0.0]).x;
            painter.vline(x, rect.y_range(), grid);
            let side =
                ["", "E", "W"][usize::from(degrees % 180 != 0) * (1 + usize::from(degrees < 0))];
            let text = format!("{}\u{b0}{side}", degrees.abs());
            painter.text(pos2(x, rect.max.y + 3.0), Align2::CENTER_TOP, text, font.clone(), DIM);
        }
        for degrees in (-90_i32..=90).step_by(30) {
            let y = place.at([0.0, f64::from(degrees).to_radians()]).y;
            painter.hline(rect.x_range(), y, grid);
            let side = ["", "N", "S"][usize::from(degrees != 0) * (1 + usize::from(degrees < 0))];
            let text = format!("{}\u{b0}{side}", degrees.abs());
            painter.text(pos2(rect.min.x - 5.0, y), Align2::RIGHT_CENTER, text, font.clone(), DIM);
        }
        painter.rect_stroke(
            rect,
            0.0,
            Stroke::new(1.0, ui.visuals().weak_text_color()),
            egui::StrokeKind::Outside,
        );
    }

    /// The whole ground tracks dim, and the last revolution up to the spacecraft, whose places are `craft`, bright.
    fn ground_tracks(
        &self,
        painter: &egui::Painter,
        place: Place,
        (seen, tracks): (&Seen, &[Vec<Vec<Spot>>]),
        craft: &[Vector3<f64>],
    ) {
        for (id, parts) in tracks.iter().enumerate() {
            let stroke = Stroke::new(1.0, craft_color(id).gamma_multiply(0.5));
            for part in parts {
                place.line(painter, part, stroke);
            }
        }
        for (id, parts) in tracks.iter().enumerate() {
            let now = self.seconds(self.playback.at);
            let from = self.seconds(seen.tracks[id].revolution(self.playback.at)[0]);
            let stroke = Stroke::new(2.0, craft_color(id));
            for part in parts {
                let first = part.partition_point(|s| s.at < from);
                let last = part.partition_point(|s| s.at <= now).max(first);
                place.line(painter, &part[first..last], stroke);
            }
            // From the last vertex to the spacecraft.
            let before = seen.tracks[id].before(self.playback.at);
            for part in unrolled([(0.0, before), (1.0, craft[id])]) {
                place.line(painter, &part, stroke);
            }
        }
    }

    /// Where the spacecraft selected last is seen from the stations; says whose height they are for.
    fn footprints(&self, painter: &egui::Painter, place: Place, craft: &[Vector3<f64>]) -> String {
        let all: Vec<_> = self.stations().collect();
        if all.is_empty() {
            return "no stations in the scenario".to_owned();
        }
        let few = all.len() <= STATIONS;
        let height = geodetic(&craft[self.craft]).height;
        for (k, _, station) in all.iter().filter(|s| few || self.selected == Object::Station(s.0)) {
            let points = footprint(station, height);
            let mut lanes = self
                .run
                .events
                .lanes
                .iter()
                .filter(|lane| lane.detector == Some(*k) && lane.craft == Some(self.craft));
            let sees = lanes.any(|lane| self.run.events.current(lane, self.playback.at).is_some());
            let stroke = if sees {
                Stroke::new(2.2, SIGHT)
            } else {
                Stroke::new(1.2, SIGHT.gamma_multiply(0.6))
            };
            for part in unrolled(points) {
                place.line(painter, &part, stroke);
            }
        }
        let which = if few { "stations'" } else { "selected station's" };
        format!("{which} masks at the height of {}, bright in contact", self.run.names[self.craft])
    }

    /// The markers and names of the stations and of what is under each spacecraft; returns where they are.
    fn ground_marks(
        &self,
        painter: &egui::Painter,
        place: Place,
        craft: &[Vector3<f64>],
        labels: &mut Labels<Name>,
    ) -> Vec<(Object, Pos2)> {
        let mut spots = vec![];
        let mut names = vec![];
        let stations: Vec<_> = self.stations().collect();
        let few = stations.len() <= STATIONS;
        for (k, name, station) in stations {
            let selected = self.selected == Object::Station(k);
            if few || selected {
                let at = place.at([station.location.longitude, station.location.latitude]);
                space::mark_station(painter, at, selected);
                spots.push((Object::Station(k), at));
                let (key, text) = (Name::Station(k), name.to_owned());
                names.push(Named { key, rank: 1, at, text, color: SIGHT });
            }
        }
        for (id, position) in craft.iter().enumerate() {
            let below = geodetic(position);
            let at = place.at([below.longitude, below.latitude]);
            let (selected, color) = (self.selected.craft() == Some(id), craft_color(id));
            space::dot(painter, at, color, selected);
            painter.circle_filled(at, 2.5, Color32::WHITE);
            spots.push((Object::Craft(id), at));
            let (key, text) = (Name::Craft(id), self.run.names[id].clone());
            names.push(Named { key, rank: u8::from(!selected), at, text, color });
        }
        let taken = spots.iter().map(|(_, p)| [p.x - 5.0, p.y - 5.0, p.x + 5.0, p.y + 5.0]);
        let taken = taken.collect();
        space::write(&painter.with_clip_rect(place.0), labels, names, taken);
        spots
    }
}

/// Darkens the side away from the Sun, which is towards the unit vector `sun` in the body's axes.
fn night(painter: &egui::Painter, place: Place, sun: &Vector3<f64>) {
    let mut mesh = Mesh::default();
    let pole = if sun.z > 0.0 { -FRAC_PI_2 } else { FRAC_PI_2 };
    let mut line = vec![];
    for k in 0..=COLUMNS {
        let longitude = f64::from(k) / f64::from(COLUMNS) * TAU - PI;
        let at = place.at([longitude, terminator(sun, longitude)]);
        line.push(at);
        for corner in [at, place.at([longitude, pole])] {
            mesh.colored_vertex(corner, Color32::from_black_alpha(140));
        }
        if k > 0 {
            let first = 2 * (k - 1);
            mesh.add_triangle(first, first + 1, first + 2);
            mesh.add_triangle(first + 1, first + 2, first + 3);
        }
    }
    painter.add(mesh);
    painter.add(Shape::line(
        line,
        Stroke::new(1.0, Color32::from_rgb(255, 250, 170).gamma_multiply(0.6)),
    ));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn places_are_named_by_their_hemispheres() {
        let place = |lon: f64, lat: f64| coordinates([lon.to_radians(), lat.to_radians()]);
        assert_eq!(place(7.5, 45.0), "45.0000\u{b0} N, 7.5000\u{b0} E");
        assert_eq!(place(-70.25, -31.8), "31.8000\u{b0} S, 70.2500\u{b0} W");
    }

    #[test]
    fn a_chart_is_twice_as_wide_as_high_with_north_up() {
        let place = Place::new(Rect::from_min_max(pos2(0.0, 0.0), pos2(400.0, 500.0)));
        assert_eq!(place.0, Rect::from_min_max(pos2(0.0, 150.0), pos2(400.0, 350.0)));
        assert_eq!(place.at([-PI, FRAC_PI_2]), pos2(0.0, 150.0));
        assert_eq!(place.at([PI / 2.0, 0.0]), pos2(300.0, 250.0));
    }
}
