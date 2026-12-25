//! The ground map: the body's chart with the ground tracks, the stations' footprints and the night (ADR 0059 item 8).
use eframe::egui;
use egui::{
    Align2, Color32, ColorImage, FontId, Mesh, Pos2, Rect, Sense, Shape, Stroke, pos2, vec2,
};
use std::cell::OnceCell;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use apsis_core::access::Station;
use apsis_core::frame::geodetic;
use apsis_io::scenario::DetectorKind;
use nalgebra::Vector3;

use super::space::{self, Name, Named, REACH, SIGHT, STATIONS};
use super::{DIM, Show, TEXT, craft_color, render};
use crate::format;
use crate::frame::Frame;
use crate::ground::{REVOLUTIONS, Spot, Stretch, footprint, terminator, unrolled};
use crate::labels::Labels;
use crate::objects::Object;
use crate::overlay::Now;
use crate::quantity::KM;
use crate::recording::{Recording, Span};
use crate::source::State;
use crate::track::{Seen, Track};

/// Of the chart as a texture: what every device can hold.
const TEXTURE: [u32; 2] = [2048, 1024];
/// Night columns.
const COLUMNS: u32 = 180;
/// Of the caption's lines, the most.
const ROWS: usize = 8;
/// Around the chart, points: over it, for the degrees at its left and under it, and at its right.
const TOP: f32 = 12.0;
const SIDE: f32 = 40.0;
const FOOT: f32 = 20.0;
const END: f32 = 14.0;

/// Each spacecraft's ground track, by id, in parts with what each is of, along seconds from the run's start.
pub(super) type Tracks = Vec<Vec<(State, Vec<Vec<Spot>>)>>;

/// The ground tracks of `run`, which is `seen` in the frame of the body's surface.
pub(super) fn tracks(run: &Recording, seen: &Seen) -> Tracks {
    let start = run.span().0;
    let along = |track: &Track| {
        let mut places = track.places().peekable();
        let part = |span: &Span| {
            let own = std::iter::from_fn(|| places.next_if(|(at, _)| *at <= span.ends.1));
            (span.state, unrolled(own.map(|(at, p)| ((at - start).to_seconds(), p))))
        };
        run.spans.iter().map(part).collect()
    };
    seen.tracks.iter().map(along).collect()
}

/// What the ground map keeps from frame to frame.
#[derive(Default)]
pub(super) struct Chart {
    /// The colour map; `None` without one, of which the status strip tells.
    texture: OnceCell<Option<egui::TextureHandle>>,
    pub tracks: Tracks,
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
        (stroke, state): (Stroke, State),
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
        match state {
            State::Recorded | State::Past => {
                painter.add(Shape::line(points, stroke));
            }
            State::Predicted => {
                painter.extend(Shape::dashed_line(&points, stroke, 9.0, 5.0));
            }
            State::Outdated => {
                painter.extend(Shape::dashed_line(&points, stroke, 2.0, 5.0));
            }
        }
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
        let scene = self.seen(Frame::Fixed);
        let seen = &scene.seen;
        let world = self.run.at(self.playback.at);
        let now = Now::new(&self.run, Frame::Fixed, self.playback.at, &world);
        let craft: Vec<_> = world.iter().map(|d| now.axes.point(&d.position)).collect();
        let (start, at) = (self.playback.span.0, self.playback.at);
        let window = [self.window.from, self.window.from + self.window.length];
        let stretches = seen.tracks.iter().map(|track| Stretch::new(track, start, window, at));
        let stretches: Vec<_> = stretches.collect();
        let text = self.about_map(&craft, &stretches);
        response.widget_info(|| {
            egui::WidgetInfo::labeled(egui::Role::Image, true, format!("ground map: {text}"))
        });
        // Under the caption, or beside it in a low panel, where the caption's lines would take most of the height.
        let beside = rect.max.x - 2.0 * (rect.height() - TOP - FOOT) - SIDE - END;
        let min = if rect.width() > 4.0 * rect.height() {
            space::caption(&painter.with_clip_rect(rect.with_max_x(beside)), text, ROWS);
            pos2(beside + SIDE, rect.min.y + TOP)
        } else {
            pos2(rect.min.x + SIDE, space::caption(&painter, text, ROWS).max.y + TOP)
        };
        let room = Rect::from_min_max(min, rect.max - vec2(END, FOOT));
        let place = Place::new(room);
        if !place.0.is_positive() {
            return;
        }
        let mut chart = std::mem::take(&mut self.chart);
        if chart.tracks.is_empty() {
            chart.tracks = tracks(&self.run, seen);
        }
        let texture = chart.texture.get_or_init(|| self.texture(ui));
        self.ground(ui, &painter, place, texture.as_ref());
        ground_tracks(&painter, place, &chart.tracks, &stretches);
        self.footprints(&painter, place, &craft);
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

    /// What the map shows, with the spacecraft at `craft`, and `stretches` of their tracks.
    fn about_map(&self, craft: &[Vector3<f64>], stretches: &[Stretch]) -> String {
        let below = geodetic(&craft[self.craft]);
        let name = &self.run.names[self.craft];
        let least = if self.window.length < 60.0 { 0.0 } else { 1.0 };
        let [from, to] =
            stretches[self.craft].drawn.map(|at| format!("T+{}", format::clock(at, least)));
        let tracks = if stretches.iter().any(|s| s.capped) {
            let most = 2.0 * REVOLUTIONS;
            format!(
                "tracks: at most {most} revolutions of the timeline's window, {name} from {from} to {to}"
            )
        } else {
            let whole = if self.window.is_whole() { "whole run" } else { "timeline's window" };
            format!("tracks: the {whole}, {from} to {to}")
        };
        let stations = self.stations().count();
        let masks = if stations == 0 {
            "no stations in the scenario".to_owned()
        } else {
            let which = if stations <= STATIONS { "stations'" } else { "selected station's" };
            format!("{which} masks at the height of {name}, bright in contact")
        };
        format!(
            "{name} over {}, {} up  |  {tracks}, bright within half a revolution of the cursor, wider before it  |  \
             ground map of {}, equirectangular, WGS 84 geodetic  |  {masks}  |  dark: the Sun's centre is under the \
             horizon",
            coordinates([below.longitude, below.latitude]),
            KM.with(below.height),
            self.run.body.name,
        )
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

    /// Where the spacecraft selected last is seen from the stations.
    fn footprints(&self, painter: &egui::Painter, place: Place, craft: &[Vector3<f64>]) {
        let all: Vec<_> = self.stations().collect();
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
                place.line(painter, &part, (stroke, State::Recorded));
            }
        }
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
        // Over the spacecraft's rings, which are larger.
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
        let taken = spots.iter().map(|(_, at)| space::marker(*at)).collect();
        space::write(&painter.with_clip_rect(place.0), labels, names, taken);
        spots
    }
}

/// Draws the `stretches` of the ground `tracks`, dim, and what is about the cursor bright, wider before it.
fn ground_tracks(painter: &egui::Painter, place: Place, tracks: &Tracks, stretches: &[Stretch]) {
    let layers = stretches.iter().zip(tracks).map(|(stretch, track)| {
        let parts = track.iter().map(|(state, parts)| (*state, stretch.layers(parts)));
        parts.collect::<Vec<_>>()
    });
    let all: Vec<_> = layers.collect();
    for (layer, (width, strength)) in [(1.0, 0.5), (1.2, 1.0), (2.6, 1.0)].into_iter().enumerate() {
        for (id, parts) in all.iter().enumerate() {
            let stroke = Stroke::new(width, craft_color(id).gamma_multiply(strength));
            for (state, layers) in parts {
                for part in &layers[layer] {
                    place.line(painter, part, (stroke, *state));
                }
            }
        }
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
