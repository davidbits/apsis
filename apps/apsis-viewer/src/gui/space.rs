//! The space viewports: the scene in a frame, its markers and labels, what is drawn over it, and the pointer on it.
use eframe::egui_wgpu::Callback;
use eframe::{egui, emath::GuiRounding as _};
use egui::{Align2, Color32, FontId, PointerButton, Pos2, Rect, Sense, Shape, Stroke, pos2, vec2};
use hifitime::Unit;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, hash_map::Entry};
use std::sync::Arc;

use super::render::{self, Scene, Shot};
use super::timeline::{event_color, glyph};
use super::{DIM, Show, TEXT, craft_color};
use crate::camera::{Camera, Focus};
use crate::crowd::{Ball, Size};
use crate::frame::Frame;
use crate::labels::{Area, Labels, PLATE, Wanted};
use crate::objects::Object;
use crate::overlay::{self, Arrow, Layers, Now, Sightline, Vector};
use crate::source::State;
use crate::view::{Eye, pick_sphere};
use crate::{body::Pose, format, interpolate::Drawn, track, track::Seen};

/// Of the eye for one point the pointer is dragged, rad.
const TURN: f64 = 0.005;
/// Of the logarithm of the distance for one point the wheel scrolls.
const ZOOM: f64 = 0.003;
/// A body of a smaller radius on the screen, px, gets a marker.
const SMALL: f64 = 3.0;

/// How near to a marker a click is on it, points.
pub(super) const REACH: f64 = 14.0;
/// This many events nearest to the cursor in time are named.
const NAMED: usize = 3;
/// From a spacecraft's marker to its arrowhead's middle, points.
const HEAD: f32 = 17.0;

/// Events nearer to each other than this share a marker, points.
const CROWD: f32 = 7.0;

/// Of an arrow square to the view, points.
const ARROW: f64 = 90.0;
/// Past this many spacecraft only the selected one's shadow arcs are drawn, and past this many stations only those that
/// are selected or in contact.
const FEW: usize = 6;
pub(super) const STATIONS: usize = 40;

/// Of a stretch in umbra, of a line of sight and of the Sun's direction.
const UMBRA: Color32 = Color32::from_rgb(96, 88, 190);
pub(super) const SIGHT: Color32 = Color32::from_rgb(245, 245, 245);
const SUNLIGHT: Color32 = Color32::from_rgb(255, 250, 170);

/// How a viewport looks at the run; a workspace keeps it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(super) struct Sight {
    pub frame: Frame,
    pub camera: Camera,
    pub layers: Layers,
}

/// A space viewport.
pub(super) struct View {
    pub sight: Sight,
    labels: Labels<Name>,
}

impl View {
    pub fn new(sight: Sight) -> Self {
        Self { sight, labels: Labels::default() }
    }

    /// Goes on with a run whose marks have other places, which `mark` finds.
    pub fn renew(&mut self, mark: impl Fn(usize) -> Option<usize>) {
        self.labels.rename(|name| match name {
            Name::Mark(k) => mark(k).map(Name::Mark),
            name => Some(name),
        });
    }
}

/// What a label in the scene or on the map names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(super) enum Name {
    Craft(usize),
    Body,
    /// By its detector.
    Station(usize),
    /// By its place in the run's marks.
    Mark(usize),
    /// By what it is and its place among the others.
    Vector(Vector, usize),
}

/// A name wanted in the scene.
pub(super) struct Named {
    pub key: Name,
    /// The lower, the sooner it is written.
    pub rank: u8,
    pub at: Pos2,
    pub text: String,
    pub color: Color32,
}

/// One frame of a viewport.
struct Look<'a> {
    now: Now<'a>,
    seen: &'a Seen,
    eye: Eye,
    pose: Pose,
    /// Every spacecraft in the viewport's frame.
    craft: Vec<Drawn>,
    arrows: Vec<Arrow>,
    painter: egui::Painter,
    /// Pixels in a point.
    scale: f64,
}

impl Look<'_> {
    /// Where `p` is on the screen, if it is in sight.
    fn place(&self, p: &Vector3<f64>) -> Option<Pos2> {
        let rect = self.painter.clip_rect();
        let [x, y] = self.eye.project(p)?.map(|x| x / self.scale);
        #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let at = rect.min + vec2(x as f32, y as f32);
        rect.contains(at).then_some(at)
    }

    /// How much of the screen `ball` takes.
    fn size(&self, ball: &Ball) -> Size {
        let distance = (ball.centre - self.eye.position).norm() - ball.radius;
        // Less than what marks share a marker over.
        let point = f64::from(CROWD) / 4.0 * self.scale;
        if self.eye.misses(&ball.centre, ball.radius) {
            Size::Unseen
        } else if ball.radius * self.eye.focal() <= point * distance {
            Size::Point
        } else {
            Size::Wide
        }
    }

    fn hidden(&self, p: &Vector3<f64>) -> bool {
        self.now.run.body.hides(&self.pose, &self.eye.position, p)
    }

    /// The lines of its arrows, each m from the eye.
    fn arrow(&self, arrow: &Arrow) -> Option<[Vec<Vector3<f64>>; 2]> {
        overlay::arrow(&self.eye, &arrow.at, &arrow.along, ARROW * self.scale)
    }
}

/// The marker of a spacecraft, `at` a place and on its way; a scenario gives it no shape.
fn mark_craft(
    painter: &egui::Painter,
    (at, way): (Pos2, Option<egui::Vec2>),
    color: Color32,
    (selected, behind): (bool, bool),
) {
    dot(painter, at, color, selected);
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

/// A spacecraft's ring, with a frame when it is selected.
pub(super) fn dot(painter: &egui::Painter, at: Pos2, color: Color32, selected: bool) {
    painter.circle_stroke(at, 6.0, Stroke::new(3.5, Color32::BLACK));
    painter.circle_stroke(at, 6.0, Stroke::new(1.5, color));
    if selected {
        frame_of(painter, at);
    }
}

fn frame_of(painter: &egui::Painter, at: Pos2) {
    let frame = Rect::from_center_size(at, vec2(17.0, 17.0));
    painter.rect_stroke(frame, 0.0, Stroke::new(1.0, Color32::WHITE), egui::StrokeKind::Middle);
}

/// A station's marker.
pub(super) fn mark_station(painter: &egui::Painter, at: Pos2, selected: bool) {
    let square = Rect::from_center_size(at, vec2(6.0, 6.0));
    painter.rect_filled(square.expand(1.5), 0.0, Color32::BLACK);
    painter.rect_filled(square, 0.0, SIGHT);
    if selected {
        frame_of(painter, at);
    }
}

/// What a label keeps out of about a marker at `at`, points.
pub(super) fn marker(at: Pos2) -> Area {
    // Less than a label's distance from its own marker, whatever the rounding.
    const HALF: f32 = 4.5;
    [at.x - HALF, at.y - HALF, at.x + HALF, at.y + HALF]
}

/// Writes the names that have room beside what is `taken`.
pub(super) fn write(
    painter: &egui::Painter,
    labels: &mut Labels<Name>,
    names: Vec<Named>,
    taken: Vec<Area>,
) {
    let rect = painter.clip_rect();
    let (wanted, galleys): (Vec<_>, Vec<_>) = names
        .into_iter()
        .map(|Named { key, rank, at, text, color }| {
            let galley = painter.layout_no_wrap(text, FontId::proportional(13.0), color);
            (Wanted { key, rank, at: at.into(), size: galley.size().into() }, (galley, color))
        })
        .unzip();
    let view = [rect.min.x, rect.min.y, rect.max.x, rect.max.y];
    let places = labels.place(&wanted, view, taken);
    for (area, (galley, color)) in places.into_iter().zip(galleys) {
        let Some([left, top, right, bottom]) = area else { continue };
        let area = Rect::from_min_max(pos2(left, top), pos2(right, bottom));
        painter.rect_filled(area.expand(PLATE), 2.0, Color32::from_black_alpha(160));
        painter.galley(area.min, galley, color);
    }
}

/// Writes `text` in at most `rows` lines at the top of the painter's area.
/// Returns the area they take.
pub(super) fn caption(painter: &egui::Painter, text: String, rows: usize) -> Rect {
    let rect = painter.clip_rect();
    let mut job = egui::text::LayoutJob::simple_singleline(text, FontId::proportional(13.0), TEXT);
    job.wrap = egui::text::TextWrapping::wrap_at_width(rect.width() - 20.0);
    job.wrap.max_rows = rows;
    let galley = painter.layout_job(job);
    let area = Rect::from_min_size(rect.min + vec2(10.0, 8.0), galley.size());
    painter.rect_filled(area.expand(PLATE), 2.0, Color32::from_black_alpha(160));
    painter.galley(area.min, galley, TEXT);
    area
}

impl Show {
    /// Draws viewport `k`.
    pub(super) fn space(&mut self, ui: &mut egui::Ui, k: usize) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        response
            .widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, true, "space viewport"));
        self.steer(ui, &response, k);
        // On whole pixels, as the scene is copied pixel for pixel.
        let rect = rect.round_to_pixels(ui.pixels_per_point());
        let scale = f64::from(ui.pixels_per_point());
        let size = [rect.width(), rect.height()].map(|x| (f64::from(x) * scale).round());
        if size[0] < 1.0 || size[1] < 1.0 {
            return;
        }

        let Sight { frame, camera, layers } = self.views[k].sight;
        let scene = self.seen(frame);
        let seen = &scene.seen;
        let mut labels = std::mem::take(&mut self.views[k].labels);
        let (run, at) = (&self.run, self.playback.at);
        let world = run.at(at);
        let now = Now::new(run, frame, at, &world);
        let (craft, pose) = (now.axes.drawn(&world), now.axes.pose(&run.body.at(at)));
        let focus = match camera.focus {
            Focus::Body => pose.centre,
            Focus::Craft(id) => craft[id].position,
        };
        let eye = camera.eye(&focus, (&pose.centre, self.radius()), size);
        // In its own axes a spacecraft is always at one place, where a push of another time would seem to be of now.
        let own = frame == Frame::Rtn(self.craft);
        // To the digits of the cursor's field.
        let blink = 0.5 * Unit::Millisecond;
        let around =
            if own { [at - blink, at + blink] } else { seen.tracks[self.craft].revolution(at) };
        let arrows = if layers.vectors { now.arrows(self.craft, around) } else { vec![] };
        let painter = ui.painter_at(rect);
        let look = Look { now, seen, eye, pose, craft, arrows, painter, scale };

        let sights = if layers.access { look.now.sightlines(self.asked_of()) } else { vec![] };
        let shot = self.shot(k, &scene, &look, &sights);
        look.painter.add(Callback::new_paint_callback(rect, shot));
        let from = look.eye.position - focus;
        let text = self.caption(frame, camera.focus, &from);
        response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, true, &text));
        caption(&look.painter, text, 1);
        let mut taken = self.rule(&look, camera.focus, from.norm());
        let legend = self.legend(&look, layers, &sights);
        // Its place first, for the labels to keep out of, and itself over the marks.
        let mut unseen = look.painter.clone();
        unseen.set_invisible();
        taken.push(Self::write_legend(&unseen, &legend));
        self.mark(&look, camera.focus, &sights, (&mut labels, taken));
        Self::write_legend(&look.painter, &legend);
        if self.dock.shown.len() > 1 && self.active == k {
            let line = Stroke::new(1.0, Color32::from_gray(150));
            look.painter.rect_stroke(rect, 0.0, line, egui::StrokeKind::Inside);
        }

        let picked = response.interact_pointer_pos().filter(|_| response.clicked());
        let picked = picked.and_then(|pointer| {
            let from = pointer - rect.min;
            self.pick(&look, [from.x, from.y].map(|x| f64::from(x) * scale))
        });
        self.views[k].labels = labels;
        if let Some(object) = picked {
            self.select(object);
        }
    }

    /// What the renderer draws of viewport `k`.
    fn shot(&self, k: usize, scene: &Arc<Scene>, look: &Look, sights: &[Sightline]) -> Shot {
        let shadows = self.views[k].sight.layers.shadows;
        let shadows = if shadows { self.shadows(look) } else { vec![] };
        let colors: Vec<_> = (0..look.craft.len()).map(craft_color).collect();
        Shot::new(
            (k, Arc::clone(scene)),
            &look.eye,
            (&self.run.body, &look.pose),
            &track::lines(&self.run, look.seen, &look.eye, self.playback.at),
            &colors,
            [&shadows, &self.over(look, sights)],
        )
    }

    /// Turns and zooms the camera of viewport `k` by the pointer, and has it in use then.
    fn steer(&mut self, ui: &egui::Ui, response: &egui::Response, k: usize) {
        let radius = self.radius();
        let camera = &mut self.views[k].sight.camera;
        // egui gives a drag to the widget it began on, and hovering to the one on top.
        if response.dragged_by(PointerButton::Secondary) {
            let by = response.drag_delta();
            camera.orbit(-f64::from(by.x) * TURN, f64::from(by.y) * TURN);
        }
        let mut used = response.clicked() || response.drag_started();
        if response.hovered() {
            let scrolled = f64::from(ui.input(|i| i.smooth_scroll_delta().y));
            camera.zoom((-scrolled * ZOOM).exp(), radius);
            used |= scrolled != 0.0;
        }
        if used {
            self.active = k;
        }
    }

    /// Whose lines of sight are drawn: the station selected, or the spacecraft that was last.
    fn asked_of(&self) -> Object {
        match self.selected {
            Object::Station(_) => self.selected,
            _ => Object::Craft(self.craft),
        }
    }

    /// The trajectories' stretches in umbra, no more than a revolution from the cursor.
    fn shadows(&self, look: &Look) -> Vec<render::Stroke> {
        let all = look.craft.len();
        let shown = (0..all).filter(|id| all <= FEW || *id == self.craft);
        let arcs = shown.flat_map(|id| {
            let around = look.seen.tracks[id].revolution(self.playback.at);
            overlay::umbras(&self.run, id, around).into_iter().map(move |ends| (id, ends))
        });
        arcs.map(|(id, ends)| render::Stroke {
            points: track::arc(&self.run, look.seen, &look.eye, id, ends),
            color: UMBRA,
            half_width: 3.2,
        })
        .collect()
    }

    /// The lines of sight and the vectors.
    fn over(&self, look: &Look, sights: &[Sightline]) -> Vec<render::Stroke> {
        let sights = sights.iter().map(|sight| render::Stroke {
            points: sight.ends.iter().map(|end| end - look.eye.position).collect(),
            color: SIGHT,
            half_width: 0.8,
        });
        let arrows = look.arrows.iter().flat_map(|arrow| {
            let color = self.arrow_color(arrow.what);
            let lines = look.arrow(arrow).into_iter().flatten();
            lines.map(move |points| render::Stroke { points, color, half_width: 1.2 })
        });
        sights.chain(arrows).collect()
    }

    fn arrow_color(&self, what: Vector) -> Color32 {
        if what == Vector::Sun { SUNLIGHT } else { craft_color(self.craft) }
    }

    /// What is drawn at `pixel`: the spacecraft or station whose marker is nearest, else the body.
    fn pick(&self, look: &Look, pixel: [f64; 2]) -> Option<Object> {
        let off = |p: &Vector3<f64>| {
            let [x, y] = look.eye.project(p)?;
            Some((x - pixel[0]).hypot(y - pixel[1])).filter(|off| *off <= REACH * look.scale)
        };
        let craft = look.craft.iter().enumerate();
        let near = craft.filter_map(|(id, c)| Some((Object::Craft(id), off(&c.position)?)));
        let centre = look.pose.centre;
        let on_body = || {
            let ray = look.eye.ray(pixel);
            off(&centre).is_some()
                || pick_sphere(&look.eye.position, &ray, &centre, self.radius()).is_some()
        };
        let nearest = near.min_by(|a, b| a.1.total_cmp(&b.1)).map(|(object, _)| object);
        nearest.or_else(|| on_body().then_some(Object::Body))
    }

    /// Markers and names, of constant size, beside what is `taken`.
    fn mark(
        &self,
        look: &Look,
        focus: Focus,
        sights: &[Sightline],
        (labels, mut taken): (&mut Labels<Name>, Vec<Area>),
    ) {
        let (run, painter) = (&self.run, &look.painter);
        // Where each spacecraft's marker is and which way it goes, unless that is along the line of sight or nowhere.
        let place = |drawn: &Drawn| {
            let at = look.place(&drawn.position)?;
            let reach = (drawn.position - look.eye.position).norm() * 1e-3;
            let way = drawn.velocity.try_normalize(1e-3).and_then(|along| {
                let way = look.place(&(drawn.position + along * reach))? - at;
                (way.length() > 0.2).then(|| way.normalized())
            });
            Some((at, way))
        };
        let places: Vec<_> = look.craft.iter().map(place).collect();
        let mut names = self.mark_events(painter, &self.marks_in_sight(look), &places, &mut taken);
        let stations = self.mark_stations(look, sights);
        taken.extend(stations.iter().map(|station| marker(station.at)));
        names.extend(stations);
        let now = self.playback.at;
        for (id, (drawn, place)) in look.craft.iter().zip(&places).enumerate() {
            let Some((at, way)) = *place else { continue };
            let selected = self.selected.craft() == Some(id);
            for at in [Some(at), way.map(|way| at + way * HEAD)].into_iter().flatten() {
                taken.push(marker(at));
            }
            let color = craft_color(id);
            let behind = look.hidden(&drawn.position);
            mark_craft(painter, (at, way), color, (selected, behind));
            let mut name = run.names[id].clone();
            if behind {
                name = format!("{name} (behind {})", run.body.name);
            }
            match run.state(now) {
                Some(State::Outdated) => name = format!("{name}, outdated prediction"),
                None => name = format!("{name}, not predicted now"),
                _ => {}
            }
            let rank = u8::from(!selected && focus != Focus::Craft(id));
            names.push(Named { key: Name::Craft(id), rank, at, text: name, color });
        }
        let centre = look.pose.centre;
        let far = (look.eye.position - centre).norm();
        if self.radius() * look.eye.focal() < SMALL * look.scale * far
            && let Some(at) = look.place(&centre)
        {
            taken.push(marker(at));
            painter.circle_stroke(at, 4.0, Stroke::new(1.5, TEXT));
            let text = run.body.name.clone();
            names.push(Named { key: Name::Body, rank: 1, at, text, color: TEXT });
        }
        for (k, arrow) in look.arrows.iter().enumerate() {
            let Some([shaft, _]) = look.arrow(arrow) else { continue };
            let tip = look.eye.position + shaft[1];
            let Some(at) = look.place(&tip).filter(|_| !look.hidden(&tip)) else { continue };
            let (key, text) = (Name::Vector(arrow.what, k), arrow.text.clone());
            names.push(Named { key, rank: 2, at, text, color: self.arrow_color(arrow.what) });
        }
        write(painter, labels, names, taken);
    }

    /// The stations on this side of the body. Returns their names.
    fn mark_stations(&self, look: &Look, sights: &[Sightline]) -> Vec<Named> {
        let few = self.stations().count() <= STATIONS;
        let mut names = vec![];
        for (k, name, station) in self.stations() {
            let selected = self.selected == Object::Station(k);
            let sees = sights.iter().any(|sight| sight.detector == k);
            if !(few || selected || sees) {
                continue;
            }
            let Some([p, up]) = look.now.station(station) else { continue };
            if up.dot(&(look.eye.position - p)) <= 0.0 {
                continue;
            }
            let Some(at) = look.place(&p) else { continue };
            mark_station(&look.painter, at, selected);
            let rank = if selected || sees { 1 } else { 4 };
            let text = name.to_owned();
            names.push(Named { key: Name::Station(k), rank, at, text, color: SIGHT });
        }
        names
    }

    /// The markers of the events `marks`, but for one that would hide a spacecraft at `places` or be taken for its
    /// arrowhead; adds them to what is `taken`. Returns the names of those nearest to the cursor in time.
    fn mark_events(
        &self,
        painter: &egui::Painter,
        marks: &[(usize, Pos2, usize)],
        places: &[Option<(Pos2, Option<egui::Vec2>)>],
        taken: &mut Vec<Area>,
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
                taken.push(marker(at));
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

    /// The events with a marker: those in the timeline's window, no more than a revolution from the cursor, that are not
    /// hidden, crowded ones as one, each with its place on the screen and its count.
    fn marks_in_sight(&self, look: &Look) -> Vec<(usize, Pos2, usize)> {
        let (marks, now) = (&self.run.events.marks, self.playback.at);
        let start = self.playback.span.0;
        let [first, last] = [self.window.from, self.window.from + self.window.length]
            .map(|s| start + s * Unit::Second);
        let near = look.seen.tracks.iter().zip(&look.seen.crowds).flat_map(|(track, crowd)| {
            let [from, to] = track.revolution(now);
            let (from, to) = (from.max(first), to.min(last));
            let among =
                marks.partition_point(|m| m.at < from)..marks.partition_point(|m| m.at <= to);
            crowd.groups(&among, |ball| look.size(ball))
        });
        let mut groups: Vec<_> = near.collect();
        groups.sort_unstable_by_key(|group| group[0]);
        let here = self.run.events.at(now);
        let mut cells = HashMap::<[i32; 2], usize>::new();
        let mut seen = Vec::<(usize, Pos2, usize)>::new();
        for group in groups {
            // The one at the cursor stands for the others.
            let next = group.get(group.partition_point(|k| *k < here.start));
            let k = *next.filter(|k| here.contains(k)).unwrap_or(&group[0]);
            let p = &look.seen.marks[k];
            let Some(at) = look.place(p) else { continue };
            #[expect(clippy::cast_possible_truncation, reason = "a place on the screen")]
            let cell = [at.x, at.y].map(|x| (x / CROWD).floor() as i32);
            match cells.entry(cell) {
                Entry::Occupied(shown) => {
                    let shown = &mut seen[*shown.get()];
                    shown.2 += group.len();
                    if here.contains(&k) && !here.contains(&shown.0) {
                        shown.0 = k;
                    }
                }
                Entry::Vacant(free) if !look.hidden(p) => {
                    free.insert(seen.len());
                    seen.push((k, at, group.len()));
                }
                Entry::Vacant(_) => {}
            }
        }
        seen
    }

    /// What is looked at, in which frame, at which scale and from where: `from` the focus to the eye, m.
    fn caption(&self, frame: Frame, focus: Focus, from: &Vector3<f64>) -> String {
        let distance = from.norm();
        format!(
            "{}  |  {}  |  selected: {}  |  true scale  |  seen from {}, yaw {:.1}\u{b0}, pitch {:.1}\u{b0}",
            self.name_of(focus),
            frame.name(&self.run),
            self.objects.name(self.selected),
            format::distance(distance),
            from.y.atan2(from.x).to_degrees(),
            (from.z / distance).asin().to_degrees()
        )
    }

    /// Draws a length across the view at the focus, `distance` m off, and the frame's axes over it. Returns the areas
    /// they and the caption take.
    fn rule(&self, look: &Look, focus: Focus, distance: f64) -> Vec<Area> {
        const AXIS: f32 = 26.0;
        let (rect, painter) = (look.painter.clip_rect(), &look.painter);
        let font = FontId::proportional(13.0);
        let meters_per_point = distance / look.eye.focal() * look.scale;
        let length = format::round_below(meters_per_point * 160.0);
        #[expect(clippy::cast_possible_truncation, reason = "at most 160")]
        let width = (length / meters_per_point) as f32;
        let from = pos2(rect.min.x + 12.0, rect.max.y - 14.0);
        let stroke = Stroke::new(1.5, TEXT);
        painter.hline(from.x..=from.x + width, from.y, stroke);
        for x in [from.x, from.x + width] {
            painter.vline(x, from.y - 5.0..=from.y + 1.0, stroke);
        }
        let text = format!("{} at {}", format::length(length), self.name_of(focus));
        painter.text(from + vec2(0.0, -8.0), Align2::LEFT_BOTTOM, text, font, TEXT);
        let mut taken = vec![
            [rect.min.x, rect.min.y, rect.max.x, rect.min.y + 26.0],
            [rect.min.x, rect.max.y - 40.0, rect.min.x + 200.0, rect.max.y],
        ];
        if rect.height() > 200.0 {
            let middle = pos2(rect.min.x + 48.0, rect.max.y - 84.0);
            for (name, axis) in look.now.frame.axes_names().into_iter().zip(0..) {
                let mut along = Vector3::zeros();
                along[axis] = 1.0;
                let seen = look.eye.orientation.inverse_transform_vector(&along);
                #[expect(clippy::cast_possible_truncation, reason = "at most 1")]
                let way = vec2(seen.x as f32, -seen.y as f32);
                painter.line_segment([middle, middle + way * AXIS], Stroke::new(1.5, DIM));
                let at = middle + way * AXIS + way * 8.0;
                let font = FontId::proportional(12.0);
                painter.text(at, Align2::CENTER_CENTER, name, font, TEXT);
            }
            let [x, y] = middle.into();
            taken.push([x - 40.0, y - 40.0, x + 40.0, y + 40.0]);
        }
        taken
    }

    /// What the lines over the trajectories are, or why there are none, with their colours.
    fn legend(&self, look: &Look, layers: Layers, sights: &[Sightline]) -> Vec<(Color32, String)> {
        let run = &self.run;
        let mut rows = vec![];
        if run.live.is_some() {
            let text = "trajectories: solid past, dashed predicted, dotted outdated";
            rows.push((craft_color(self.craft), text.to_owned()));
        }
        if layers.vectors {
            let name = &run.names[self.craft];
            let sun = look.arrows.iter().any(|a| a.what == Vector::Sun);
            let text = format!("vectors of {name}: directions, all of one length");
            rows.push((craft_color(self.craft), text));
            let towards = if sun { "towards the Sun" } else { "Sun: not computed: no ephemeris" };
            rows.push((SUNLIGHT, towards.to_owned()));
        }
        if layers.access {
            let detected = run
                .physics
                .detectors
                .iter()
                .any(|d| !matches!(d.kind, apsis_io::scenario::DetectorKind::Eclipse { .. }));
            let of = self.objects.name(self.asked_of());
            let under_way: Vec<_> = sights
                .iter()
                .map(|sight| {
                    let event = &run.events.all[sight.event];
                    format!("{} {}", event.kind.name(), event.what)
                })
                .collect();
            rows.push((
                SIGHT,
                match (detected, under_way.is_empty()) {
                    (false, _) => {
                        "lines of sight: not computed: no access or line_of_sight detector"
                            .to_owned()
                    }
                    (true, true) => format!("lines of sight of {of}: none now"),
                    (true, false) => format!("lines of sight of {of}: {}", under_way.join(", ")),
                },
            ));
        }
        if layers.shadows {
            let text = if overlay::has_umbra(run) {
                "in umbra, a revolution before and after"
            } else {
                "umbra: not computed: no umbra detector"
            };
            rows.push((UMBRA, text.to_owned()));
        }
        rows
    }

    /// Writes `rows`, each with its colour, at the bottom right. Returns the area they take.
    fn write_legend(painter: &egui::Painter, rows: &[(Color32, String)]) -> Area {
        let rect = painter.clip_rect();
        // Beside the length at the left there is no room for it in a narrow viewport.
        let room = rect.width() - 230.0;
        if room < 120.0 {
            return [rect.max.x, rect.max.y, rect.max.x, rect.max.y];
        }
        let mut least = rect.max.x;
        for (k, (color, text)) in rows.iter().rev().enumerate() {
            let font = FontId::proportional(12.0);
            let mut job = egui::text::LayoutJob::simple_singleline(text.clone(), font, DIM);
            job.wrap = egui::text::TextWrapping::truncate_at_width(room);
            let galley = painter.layout_job(job);
            let y = rect.max.y - 14.0 - 16.0 * k as f32;
            let x = rect.max.x - 10.0 - galley.size().x;
            let min = pos2(x, y - galley.size().y / 2.0);
            let plate = Rect::from_min_size(min, galley.size()).expand2(vec2(2.0, 0.0));
            painter.rect_filled(plate, 2.0, Color32::from_black_alpha(160));
            painter.galley(min, galley, DIM);
            painter.hline(x - 24.0..=x - 6.0, y, Stroke::new(3.0, *color));
            least = least.min(x - 24.0);
        }
        [least, rect.max.y - 6.0 - 16.0 * rows.len() as f32, rect.max.x, rect.max.y]
    }
}
