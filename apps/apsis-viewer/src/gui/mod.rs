//! The viewer's window: the status strip and, tiled under it, the space viewports, the ground map, the timeline and the
//! panels (ADR 0059, steps 1 to 4).
use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use apsis_sim::world::SpacecraftConfig;
use eframe::{egui, egui_wgpu, wgpu};
use egui::containers::menu::{MenuButton, MenuConfig};
use egui::{Color32, Key, RichText};
use egui_tiles::TileId;
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;

use crate::board::Progress;
use crate::camera::{Camera, FOV, Focus};
use crate::cursor::Playback;
use crate::format;
use crate::frame::Frame;
use crate::objects::{Object, Objects};
use crate::overlay::Layers;
use crate::palette::Names;
use crate::quantity::Quantity;
use crate::recording::Recording;
use crate::source::{Live, State};
use crate::timeline::{Row, Window};
use crate::track::Track;
use dock::{Dock, Pane};
use follow::{Follower, Model, Wanted};
use keys::Command;
use palette::{Palette, Search, Target};
use render::Scene;
use space::{Sight, View};
use watch::plate;

mod dock;
mod follow;
mod inspector;
mod keys;
mod map;
mod palette;
pub mod picture;
mod plot;
mod render;
mod space;
mod timeline;
mod tree;
mod watch;

/// At least 7:1 on the panels and on space (ADR 0059 item 5).
const TEXT: Color32 = Color32::from_gray(200);
/// For what is said about a value: 7:1 on the panels still.
const DIM: Color32 = Color32::from_gray(165);
/// Told apart by hue, and none is a red or an amber: those are warnings and cautions (ADR 0059 item 5).
const CRAFT: [Color32; 6] = [
    Color32::from_rgb(90, 205, 255),
    Color32::from_rgb(255, 150, 225),
    Color32::from_rgb(150, 235, 120),
    Color32::from_rgb(185, 160, 255),
    Color32::from_rgb(230, 235, 240),
    Color32::from_rgb(70, 225, 190),
];

/// The plate behind a caution, and what a warning is drawn in.
const CAUTION: Color32 = Color32::from_rgb(255, 190, 60);
const WARNING: Color32 = Color32::from_rgb(255, 120, 105);

/// Of what is not of the latest plan, of what is, and the line at a session's now.
const OUTDATED: Color32 = Color32::from_rgb(58, 46, 22);
const PREDICTED: Color32 = Color32::from_rgb(38, 72, 110);
const NOW: Color32 = Color32::from_rgb(120, 230, 255);

/// Viewports at most (ADR 0059 item 1).
const VIEWS: usize = 4;

/// The colour of spacecraft `id`; past six they repeat, and the labels tell them apart.
fn craft_color(id: usize) -> Color32 {
    CRAFT[id % CRAFT.len()]
}

/// How the interface is to start, each part from the default when absent.
#[derive(Clone, Debug, Default)]
pub struct Aim {
    /// What the camera looks at.
    pub focus: Option<Focus>,
    /// From the focus, m.
    pub distance: Option<f64>,
    /// Of the eye about the frame's z axis from x, rad.
    pub yaw: Option<f64>,
    /// Of the eye above the frame's xy plane, rad.
    pub pitch: Option<f64>,
    /// The timeline's length about the cursor, s.
    pub timeline: Option<f64>,
    /// The palette is open on this text.
    pub palette: Option<String>,
    /// The window's width, points, for the layout; 1600 or more when absent.
    pub width: Option<f32>,
}

/// A run on show.
struct Show {
    /// Shared with the threads that evaluate its series.
    run: Arc<Recording>,
    /// The run in each frame that a viewport or the map shows.
    seen: HashMap<Frame, Arc<Scene>>,
    /// Those that can be chosen.
    frames: Vec<Frame>,
    playback: Playback,
    /// The viewports, open or not, and the one in use, which commands are for.
    views: [View; VIEWS],
    active: usize,
    chart: map::Chart,
    /// The events by lane, and what of them the timeline shows.
    rows: Vec<Row>,
    window: Window,
    /// The first lane shown, and how far the lanes are scrolled, in lanes.
    lane: usize,
    scrolled: f32,
    /// What the palette finds, and the palette while it is open.
    found_by: Names,
    palette: Option<Palette>,
    epoch: Field,
    rate: Field,
    /// Why the text typed last was refused.
    refused: Option<String>,
    dock: Dock,
    /// What can be selected, what is, and the spacecraft selected last, which plots are of.
    objects: Objects,
    selected: Object,
    craft: usize,
    /// The tree's filter, the objects whose rows are folded away, and the rows on show; `None` before they are sought.
    filter: String,
    closed: HashSet<Object>,
    rows_shown: Option<Vec<usize>>,
    /// Whether the tree is to bring the selection into sight, and how far it is scrolled, points.
    reveal: bool,
    tree_top: f32,
    /// The series on show, and the windows of the plots that do not follow the timeline.
    curves: HashMap<(usize, Quantity), plot::Drawn>,
    windows: HashMap<TileId, Window>,
    /// The field that was typed into, and was not to be.
    typed: Option<(Object, String)>,
    /// The name to save the layout under.
    naming: String,
}

/// What the workspace of plots shows beside the altitude: the battery, where there is one.
fn second_plot(run: &Recording) -> Quantity {
    let battery = |c: &SpacecraftConfig| c.subsystems.as_ref().is_some_and(|s| s.battery.is_some());
    if run.config().iter().any(battery) { Quantity::Energy } else { Quantity::Speed }
}

/// The viewer's interface.
#[derive(Default)]
pub struct App {
    show: Option<Show>,
    /// Who makes ready what is new in the session on show.
    follower: Option<Follower>,
}

impl App {
    /// An interface with no run loaded.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An interface showing `run`, paused at `at`, or the nearer end of the run.
    #[must_use]
    pub fn open(run: Recording, at: Epoch, mut aim: Aim) -> Self {
        let mut playback = Playback::new(run.span());
        playback.seek(at);
        let start = run.span().0;
        let total = run.length();
        let objects = Objects::new(&run);
        let craft = match aim.focus {
            Some(Focus::Craft(id)) => id,
            _ => 0,
        };
        let camera = Camera::towards(Focus::Body, &Vector3::x(), 0.0);
        let layers = Layers { vectors: true, access: true, shadows: true };
        let sight = Sight { frame: Frame::Inertial, camera, layers };
        let mut show = Show {
            dock: Dock::new(second_plot(&run), run.live.is_some()),
            selected: Object::Craft(craft),
            craft,
            filter: String::new(),
            closed: objects.closed(),
            rows_shown: None,
            reveal: true,
            tree_top: 0.0,
            curves: HashMap::new(),
            windows: HashMap::new(),
            typed: None,
            naming: String::new(),
            objects,
            rows: Row::of(&run.events, start),
            window: Window::new(total),
            lane: 0,
            scrolled: 0.0,
            found_by: Names::new::<&str>([]),
            palette: aim.palette.take().map(|text| Palette::new(text, false)),
            views: [sight; VIEWS].map(View::new),
            active: 0,
            chart: map::Chart::default(),
            seen: HashMap::new(),
            frames: Frame::offered(&run).collect(),
            run: Arc::new(run),
            playback,
            epoch: Field::default(),
            rate: Field::default(),
            refused: None,
        };
        show.found_by = palette::names(&show.run, &show.frames, &show.objects);
        show.start(&aim);
        Self { show: Some(show), follower: None }
    }

    /// Shows what `live`, the session of the run on show, publishes from now on.
    pub fn follow(&mut self, live: Live) {
        if let Some(show) = &self.show {
            self.follower = Some(Follower::new(show.run.name.clone(), live, show.wanted()));
        }
    }

    /// Goes on with `run`, the one on show as it is now.
    pub fn renew(&mut self, run: Recording) {
        if let Some(show) = &mut self.show {
            show.take(Model::new(run, &show.wanted()));
        }
    }

    /// Does what the palette offers first for `text`; refused when it offers nothing.
    pub fn perform(&mut self, text: &str) -> Result<(), String> {
        let show = self.show.as_mut().ok_or("no run loaded")?;
        let search = Search::new(text.to_owned(), false);
        let target = show.target(&show.find(&search, None), 0);
        let target = target.ok_or_else(|| show.nothing(text))?;
        // One from before is not of this.
        let before = show.refused.take();
        show.go(target);
        if let Some(why) = std::mem::replace(&mut show.refused, before) { Err(why) } else { Ok(()) }
    }

    /// Waits for every series that is being evaluated, for a picture that has it.
    fn wait(&mut self) {
        if let Some(show) = &mut self.show {
            show.curves.values_mut().for_each(plot::Drawn::wait);
        }
    }

    /// Keeps the named workspaces in `file`, and offers those that are in it.
    pub fn keep(&mut self, file: PathBuf) -> Result<(), String> {
        self.show.as_mut().map_or(Ok(()), |show| show.dock.keep(file))
    }

    /// Keeps the named workspaces in `file`, which the user did not name: when it cannot be read, the strip says why, and
    /// there are only those that come with the viewer.
    pub fn keep_default(&mut self, file: PathBuf) {
        if let Some(show) = &mut self.show {
            show.refused = show.dock.keep(file).err();
        }
    }

    /// Prepares `renderer`, egui's, to draw the run in a pass with colours in `format`; without it the viewport has
    /// markers and labels only. Refuses a colour map that does not decode.
    pub fn install(
        &self,
        renderer: &mut egui_wgpu::Renderer,
        gpu: (&wgpu::Device, &wgpu::Queue, wgpu::TextureFormat),
    ) -> Result<(), image::ImageError> {
        let Some(Show { run, .. }) = &self.show else { return Ok(()) };
        if let Some(follower) = &self.follower {
            follower.draw_on(gpu.0.clone());
        }
        let map = run.body.map.as_deref().ok().map(render::decode).transpose()?;
        render::install(renderer, gpu, (run.body.radii, map));
        Ok(())
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        self.frame(ui);
    }
}

impl App {
    /// Lays out one frame in `ui`, the root.
    pub fn frame(&mut self, ui: &mut egui::Ui) {
        ui.visuals_mut().override_text_color = Some(TEXT);
        if let Some(show) = &mut self.show {
            if let Some(follower) = &self.follower {
                if let Some(model) = follower.next(show.wanted()) {
                    follower.retire(show.take(model));
                }
                // For what is ready by then.
                ui.ctx().request_repaint_after(Duration::from_millis(33));
            }
            show.ui(ui);
            return;
        }
        egui::Panel::top("status").show(ui, |ui| ui.label("no run loaded: no epoch or rate"));
        egui::Panel::bottom("timeline").show(ui, |ui| ui.label("no run loaded: no time span"));
        egui::CentralPanel::default()
            .frame(space_frame(ui))
            .show(ui, |ui| ui.label("no run loaded: nothing to draw"));
    }
}

/// ADR 0059: dark grey panels, black space.
fn space_frame(ui: &egui::Ui) -> egui::Frame {
    egui::Frame::central_panel(ui.style()).fill(Color32::BLACK)
}

impl Show {
    /// What is on show of the run.
    fn wanted(&self) -> Wanted {
        let map = self.dock.shows(Pane::Map);
        let mut frames: Vec<_> = self.dock.views().map(|k| self.views[k].sight.frame).collect();
        frames.extend(map.then_some(Frame::Fixed));
        let plots = self.dock.plots().map(|plot| (self.plotted(&plot), plot.quantity));
        let curves = plots.filter(|(id, _)| *id < self.run.names.len()).collect();
        let search = self.palette.as_ref().map(|palette| palette.search.clone());
        Wanted { frames, curves, map, search }
    }

    /// Goes on with `model`, of the same session, and returns what was shown. A cursor that rests at now stays there.
    fn take(&mut self, mut model: Model) -> Model {
        let chosen = self.chosen();
        let playback = &mut self.playback;
        let rests = !playback.playing && playback.at == self.run.now;
        playback.span = model.run.span();
        playback.seek(if rests { model.run.now } else { playback.at });
        std::mem::swap(&mut self.run, &mut model.run);
        std::mem::swap(&mut self.rows, &mut model.rows);
        std::mem::swap(&mut self.found_by, &mut model.found_by);
        std::mem::swap(&mut self.seen, &mut model.seen);
        std::mem::swap(&mut self.curves, &mut model.curves);
        std::mem::swap(&mut self.chart.tracks, &mut model.tracks);
        let total = self.run.length();
        self.window.resize(total);
        self.windows.values_mut().for_each(|window| window.resize(total));
        // All that was kept by a mark's place.
        let mark = |k| self.run.events.mark_of(&model.run.events, k);
        self.views.iter_mut().for_each(|view| view.renew(mark));
        let chosen = match chosen {
            Some(Target::Mark(k)) => mark(k).map(Target::Mark),
            other => other,
        };
        self.renew_palette(chosen, model.found.take());
        model
    }

    fn ui(&mut self, ui: &mut egui::Ui) {
        let before = self.playback.at;
        for command in keys::pressed(ui.ctx()) {
            self.obey(command);
        }
        self.playback.advance(Duration::from_secs_f32(ui.input(|i| i.stable_dt)));
        if self.playback.rate() != 0.0 {
            ui.ctx().request_repaint();
        }
        if self.playback.at != before {
            self.reveal_cursor();
        }
        let top = egui::Panel::top("status").show(ui, |ui| {
            let asked = ui.horizontal(|ui| self.strip(ui)).inner;
            self.health(ui);
            asked
        });
        let mut asked = top.inner;
        let panels = egui::CentralPanel::default().frame(egui::Frame::new());
        asked.extend(panels.show(ui, |ui| self.panels(ui)).inner);
        self.curves.retain(|_, drawn| std::mem::take(&mut drawn.used));
        // The next frame's, with those a viewport was just given.
        let frames = self.wanted().frames;
        self.seen.retain(|frame, _| frames.contains(frame));
        asked.extend(self.palette(ui.ctx()));
        for target in asked {
            self.go(target);
            ui.ctx().request_repaint();
        }
    }

    /// Looks at the run as asked.
    fn start(&mut self, aim: &Aim) {
        self.dock.fit(aim.width.unwrap_or(f32::INFINITY));
        self.look_at(aim.focus.unwrap_or(Focus::Body));
        let radius = self.radius();
        let camera = &mut self.views[0].sight.camera;
        if let Some(distance) = aim.distance {
            camera.distance = distance;
        }
        camera.orbit(
            aim.yaw.map_or(0.0, |yaw| yaw - camera.yaw),
            aim.pitch.map_or(0.0, |pitch| pitch - camera.pitch),
        );
        camera.zoom(1.0, radius);
        if let Some(length) = aim.timeline {
            let total = self.window.length;
            let at = self.seconds(self.playback.at);
            self.window.zoom(length / total, at);
            self.window.pan(at - self.window.from - self.window.length / 2.0);
        }
    }

    /// Brings the cursor into the sight of the timeline and of every plot.
    fn reveal_cursor(&mut self) {
        let at = self.seconds(self.playback.at);
        self.window.reveal(at);
        self.windows.values_mut().for_each(|window| window.reveal(at));
    }

    /// The one selection, of the tree, the scene, the timeline, the palette, the plots and the inspector.
    fn select(&mut self, object: Object) {
        self.selected = object;
        self.craft = object.craft().unwrap_or(self.craft);
        self.reveal = true;
        if let Object::Part(id, _) = object
            && self.closed.remove(&Object::Craft(id))
        {
            self.rows_shown = None;
        }
    }

    fn go(&mut self, target: Target) {
        match target {
            Target::Command(command) => self.obey(command),
            Target::Select(object) => self.select(object),
            Target::Object(object) => {
                self.select(object);
                self.look_at(object.focus());
            }
            Target::Plot(quantity) => self.dock.plot(quantity, quantity.owner(&self.run)),
            Target::Workspace(name) => {
                let views = self.dock.open(&name);
                self.restore(&views);
            }
            Target::Save(name) => {
                let views = self.views.iter().map(|view| view.sight).collect();
                self.refused = self.dock.save(&name, views).err();
            }
            Target::Frame(frame) => self.look_in(frame),
            Target::Camera([yaw, pitch, distance]) => {
                let (radius, camera) = (self.radius(), self.camera());
                camera.orbit(yaw - camera.yaw, pitch - camera.pitch);
                camera.distance = distance;
                camera.zoom(1.0, radius);
            }
            Target::Focus(focus) => self.look_at(focus),
            Target::Mark(k) => {
                let mark = self.run.events.marks[k];
                self.select(Object::Craft(self.run.events.all[mark.event].craft));
                self.jump(mark.at);
            }
            Target::Instant(id, at) => {
                self.select(Object::Craft(id));
                self.jump(at);
            }
            Target::Epoch(at) => self.jump(at),
            Target::Rate(rate) => self.playback.ask(rate),
        }
    }

    /// Goes to `to` and stays there.
    fn jump(&mut self, to: Epoch) {
        self.playback.playing = false;
        self.playback.seek(to);
        self.reveal_cursor();
    }

    fn obey(&mut self, command: Command) {
        let playback = &mut self.playback;
        let (at, (start, end)) = (playback.at, playback.span);
        match command {
            Command::PlayPause => playback.playing = !playback.playing,
            Command::Reverse => playback.ask(-playback.asked),
            Command::Faster(factor) => playback.ask(playback.asked * factor),
            Command::Slower(factor) => playback.ask(playback.asked / factor),
            Command::EventBack => self.jump(self.run.events.step(at, true).unwrap_or(start)),
            Command::EventOn => self.jump(self.run.events.step(at, false).unwrap_or(end)),
            Command::SampleBack => self.jump(self.run.step(at, true)),
            Command::SampleOn => self.jump(self.run.step(at, false)),
            Command::RunStart => self.jump(start),
            Command::RunEnd => self.jump(end),
            Command::Zoom(factor) => {
                let at = self.seconds(at);
                self.window.reveal(at);
                self.window.zoom(factor, at);
            }
            Command::Pan(share) => self.window.pan(share * self.window.length),
            Command::Whole => self.window.zoom(f64::INFINITY, 0.0),
            Command::Objects => self.dock.toggle(Pane::Objects),
            Command::Inspector => self.dock.toggle(Pane::Inspector),
            Command::Map => self.dock.toggle(Pane::Map),
            Command::Margins => self.dock.toggle(Pane::Margins),
            Command::Alerts => self.dock.toggle(Pane::Alerts),
            Command::Now if self.run.live.is_some() => self.jump(self.run.now),
            Command::Now => self.refused = Some("a finished run has no now".to_owned()),
            Command::GoTo => self.palette = Some(Palette::new(String::new(), true)),
            Command::Palette => {
                self.palette = match self.palette {
                    Some(_) => None,
                    None => Some(Palette::new(String::new(), false)),
                }
            }
            command => self.obey_view(command),
        }
    }

    /// A command for the viewport in use.
    fn obey_view(&mut self, command: Command) {
        let sight = &mut self.views[self.active].sight;
        let focus = sight.camera.focus;
        let layers = &mut sight.layers;
        match command {
            Command::Follow => self.look_at(match focus {
                Focus::Body => Focus::Craft(0),
                Focus::Craft(id) if id + 1 < self.run.names.len() => Focus::Craft(id + 1),
                Focus::Craft(_) => Focus::Body,
            }),
            Command::Vectors => layers.vectors = !layers.vectors,
            Command::Access => layers.access = !layers.access,
            Command::Shadows => layers.shadows = !layers.shadows,
            Command::Viewport => match self.dock.viewport(self.active) {
                Some(k) => {
                    self.views[k] = View::new(*sight);
                    self.active = k;
                }
                None => self.refused = Some(format!("no more than {VIEWS} viewports")),
            },
            Command::CloseViewport if self.active == 0 => {
                self.refused = Some("the first viewport stays".to_owned());
            }
            Command::CloseViewport => {
                self.dock.close(self.active);
                self.active = 0;
            }
            Command::NextViewport => {
                let views: Vec<_> = self.dock.views().collect();
                let next = views.iter().find(|k| **k > self.active);
                self.active = *next.unwrap_or(&views[0]);
            }
            Command::LookAtAll => self.look(Focus::Body, true),
            _ => {}
        }
    }

    /// Of the central body, m; zero for one of unknown size.
    fn radius(&self) -> f64 {
        self.run.body.radii.map_or(0.0, |r| r.max())
    }

    /// The run in `frame`.
    fn seen(&mut self, frame: Frame) -> Arc<Scene> {
        let new = || Arc::new(Scene::new(&self.run, frame));
        Arc::clone(self.seen.entry(frame).or_insert_with(new))
    }

    /// The camera of the viewport in use.
    fn camera(&mut self) -> &mut Camera {
        &mut self.views[self.active].sight.camera
    }

    fn look_at(&mut self, focus: Focus) {
        self.look(focus, false);
    }

    /// Puts the camera of the viewport in use on `focus` from where it is well seen: the central body with the trajectory
    /// of the spacecraft selected around it, or `all`, from between it and the Sun; a spacecraft from above and beside
    /// its orbit, with all others around it when the frame is its own.
    fn look(&mut self, focus: Focus, all: bool) {
        let (at, radius) = (self.playback.at, self.radius());
        let frame = self.views[self.active].sight.frame;
        let scene = self.seen(frame);
        let seen = &scene.seen;
        let craft = self.run.at(at);
        let axes = frame.axes(&self.run, at, &craft);
        let body = self.run.body.at(at);
        let of = |id: usize| {
            let unit = |v: Vector3<f64>| v.try_normalize(0.0).unwrap_or_default();
            let (up, normal) =
                (unit(craft[id].position), craft[id].position.cross(&craft[id].velocity));
            (up, unit(normal))
        };
        let widest = seen.tracks.iter().map(Track::extent).fold(0.0, f64::max);
        let whole = |reach: f64| reach * 1.1 / (FOV / 2.0).sin();
        let (direction, distance) = match focus {
            Focus::Body => {
                let (up, normal) = of(self.craft);
                let reach = if all { widest } else { seen.tracks[self.craft].extent() };
                let off = axes.point(&body.centre).norm();
                let direction = up + body.sun.unwrap_or_default() + normal * 0.5;
                (direction, whole(reach.max(radius) + off))
            }
            Focus::Craft(id) => {
                let (up, normal) = of(id);
                let near = craft[id].position.norm() * 0.1;
                let alone = frame != Frame::Rtn(id) || widest == 0.0;
                (up + normal, if alone { near } else { whole(widest) })
            }
        };
        let mut camera = Camera::towards(focus, &axes.direction(&direction), distance);
        camera.zoom(1.0, radius);
        *self.camera() = camera;
    }

    /// Shows the viewport in use in `frame`: from the same side as before, but for the frame of a spacecraft, which is
    /// then looked at, or left.
    fn look_in(&mut self, frame: Frame) {
        let sight = &mut self.views[self.active].sight;
        let before = std::mem::replace(&mut sight.frame, frame);
        let focus = sight.camera.focus;
        match (before, frame) {
            _ if before == frame => {}
            (_, Frame::Rtn(id)) => self.look_at(Focus::Craft(id)),
            (Frame::Rtn(_), _) => self.look_at(focus),
            _ => {
                let at = self.playback.at;
                let world = self.run.at(at);
                let [old, new] = [before, frame].map(|f| f.axes(&self.run, at, &world));
                let camera = self.camera();
                let direction = new.direction(&old.undirection(&camera.direction()));
                *camera = Camera::towards(focus, &direction, camera.distance);
            }
        }
    }

    /// Looks at the run as a workspace of the user's kept it, as far as this run has what was looked at.
    fn restore(&mut self, sights: &[Sight]) {
        for (view, sight) in self.views.iter_mut().zip(sights) {
            view.sight = *sight;
            if !self.frames.contains(&sight.frame) {
                view.sight.frame = Frame::Inertial;
            }
            if matches!(sight.camera.focus, Focus::Craft(id) if id >= self.run.names.len()) {
                view.sight.camera.focus = Focus::Body;
            }
        }
        self.active = 0;
    }

    /// Viewport `k`'s frame and what is drawn over it, to be chosen; returns what is, for the viewport then in use.
    fn view_bar(&mut self, ui: &mut egui::Ui, k: usize) -> Option<Target> {
        let Sight { frame, layers, .. } = self.views[k].sight;
        let mut asked = None;
        let stays = MenuConfig::new().close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside);
        MenuButton::new("Show").config(stays).ui(ui, |ui| {
            for (on, name, command) in [
                (layers.vectors, "Vectors of the selection", Command::Vectors),
                (layers.access, "Lines of sight of the selection", Command::Access),
                (layers.shadows, "Shadow arcs", Command::Shadows),
            ] {
                if ui.selectable_label(on, name).clicked() {
                    asked = Some(Target::Command(command));
                }
            }
        });
        ui.menu_button(format!("Frame: {}", frame.name(&self.run)), |ui| {
            const ROW: f32 = 18.0;
            ui.set_min_width(300.0);
            if let Some(why) = Frame::Fixed.absent(&self.run) {
                let text = format!("{}-fixed: {why}", self.run.body.name);
                ui.label(RichText::new(text).color(DIM));
            }
            let area = egui::ScrollArea::vertical().max_height(420.0);
            area.show_rows(ui, ROW, self.frames.len(), |ui, range| {
                for other in &self.frames[range] {
                    if ui.selectable_label(*other == frame, other.name(&self.run)).clicked() {
                        asked = Some(Target::Frame(*other));
                        ui.close();
                    }
                }
            });
        });
        if asked.is_some() {
            self.active = k;
        }
        asked
    }

    fn name_of(&self, focus: Focus) -> &str {
        match focus {
            Focus::Body => &self.run.body.name,
            Focus::Craft(id) => &self.run.names[id],
        }
    }

    /// Simulated seconds from the run's start to `at`.
    fn seconds(&self, at: Epoch) -> f64 {
        (at - self.playback.span.0).to_seconds()
    }

    /// The epoch typed as `text`, or why there is no going there.
    fn epoch_of(&self, text: &str) -> Result<Epoch, String> {
        let (start, end) = self.playback.span;
        // What is shown is rounded, so an end typed as shown may be past the end itself.
        let slack = 1 * Unit::Millisecond;
        match format::parse_utc(text) {
            Some(to) if to >= start - slack && to <= end + slack => Ok(to),
            Some(to) if self.run.live.is_some() && to > end && to <= self.run.planned => {
                Err(match self.run.board.progress {
                    Progress::Stopped => format!("{text} is not predicted: the session ended"),
                    Progress::Failed(_) => {
                        format!("{text} is not predicted: the prediction failed")
                    }
                    _ => format!("{text} is not predicted yet"),
                })
            }
            Some(_) => Err(format!("{text} is outside the run")),
            None => {
                let shown = format::utc(self.playback.at);
                Err(format!("'{text}' is not an epoch such as {shown}"))
            }
        }
    }

    /// The menus of the workspaces and the panels; returns what is chosen in them.
    fn menus(&mut self, ui: &mut egui::Ui) -> Option<Target> {
        let mut asked = None;
        let changed = if self.dock.changed() { ", changed" } else { "" };
        let stays = MenuConfig::new().close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside);
        // In a narrow window the state of the clock, further on, needs the room.
        let title = if ui.ctx().content_rect().width() < 1200.0 { "" } else { "Workspace: " };
        let name = format!("{title}{}{changed}", self.dock.current);
        MenuButton::new(name).config(stays).ui(ui, |ui| {
            for name in self.dock.names() {
                if ui.selectable_label(name == self.dock.current, name).clicked() {
                    asked = Some(Target::Workspace(name.to_owned()));
                    ui.close();
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                let label = ui.label("Save the layout as");
                let edit = egui::TextEdit::singleline(&mut self.naming).desired_width(120.0);
                let edit = ui.add(edit).labelled_by(label.id);
                let entered = edit.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
                if ui.button("Save").clicked() || entered {
                    asked = Some(Target::Save(std::mem::take(&mut self.naming)));
                    ui.close();
                }
            });
            if self.dock.own() && ui.button(format!("Delete {}", self.dock.current)).clicked() {
                self.refused = self.dock.delete().err();
                ui.close();
            }
        });
        ui.menu_button("Panels", |ui| {
            for (pane, name, key, command) in [
                (Pane::Objects, "Objects", "O", Command::Objects),
                (Pane::Inspector, "Inspector", "I", Command::Inspector),
                (Pane::Map, "Ground map", "M", Command::Map),
                (Pane::Margins, "Margin board", "B", Command::Margins),
                (Pane::Alerts, "Alerts", "A", Command::Alerts),
            ] {
                let item = egui::Button::selectable(self.dock.shows(pane), name);
                if ui.add(item.shortcut_text(key)).clicked() {
                    asked = Some(Target::Command(command));
                }
            }
            if ui.add(egui::Button::new("New viewport").shortcut_text("V")).clicked() {
                asked = Some(Target::Command(Command::Viewport));
            }
            ui.menu_button(format!("New plot of {}", self.run.names[self.craft]), |ui| {
                asked = self.quantities(ui, self.craft).map(Target::Plot).or(asked.take());
            });
        });
        asked
    }

    /// Whose the states at `at` are.
    fn state(&self, ui: &mut egui::Ui, at: Epoch) {
        let run = &self.run;
        match run.state(at) {
            Some(State::Recorded) => ui.label("RECORDED"),
            Some(State::Past) => ui.label("PAST, AS PREDICTED THEN"),
            Some(State::Predicted) if at == run.now => {
                ui.label(RichText::new("NOW, AS ESTIMATED").color(NOW))
            }
            Some(State::Predicted) => ui.label("PREDICTED"),
            Some(State::Outdated) => ui.label(plate("OUTDATED PREDICTION")),
            None => ui.label(plate("NOT PREDICTED")),
        };
    }

    /// Under the strip, which is cut in a narrow window: of a session a line on how it is, always there; then all that
    /// has gone wrong, whole, each from a line of its own on.
    fn health(&self, ui: &mut egui::Ui) {
        let run = &self.run;
        let mut wrong = vec![];
        if let Some(health) = &run.live {
            let reach = format::elapsed(self.seconds(run.reach()));
            let progress = match &run.board.progress {
                Progress::Awaited => "no prediction yet".to_owned(),
                Progress::Growing => format!("predicted to T+{reach} so far"),
                Progress::Whole => "predicted to the end".to_owned(),
                Progress::Failed(_) | Progress::Stopped if run.predicted() => {
                    format!("predicted to T+{reach} only")
                }
                Progress::Failed(_) | Progress::Stopped => "no prediction".to_owned(),
            };
            ui.horizontal(|ui| {
                if health.ended.is_some() {
                    ui.label(plate("SESSION ENDED"));
                }
                if matches!(run.board.progress, Progress::Failed(_)) {
                    ui.label(plate("PREDICTION FAILED"));
                }
                ui.label(format!("{progress}  |  {}: {}", self.alerts_held(), self.alert_counts()));
            });
            wrong.extend(health.ended.iter().filter_map(|how| how.as_ref().err().cloned()));
            wrong.extend(health.refused.clone());
            if let Progress::Failed(why) = &run.board.progress {
                wrong.push(if run.predicted() {
                    format!("the prediction failed at T+{reach}: {why}")
                } else {
                    format!("no prediction: {why}")
                });
            }
        }
        for caveat in &run.caveats {
            ui.add(egui::Label::new(caveat).wrap());
        }
        for why in wrong.iter().chain(&self.refused) {
            ui.add(egui::Label::new(plate(why)).wrap());
        }
    }

    /// One line: what does not fit is cut and shown whole under the pointer, so what must be read is not in it. Returns
    /// what its menus ask for.
    fn strip(&mut self, ui: &mut egui::Ui) -> Vec<Target> {
        ui.strong(&self.run.name);
        ui.separator();
        let asked = self.menus(ui);
        ui.separator();
        let at = self.playback.at;
        self.state(ui, at);
        ui.separator();
        if let Some(text) = self.epoch.ui(ui, "UTC", format::utc(at), 200.0) {
            self.refused = self.epoch_of(&text).map(|to| self.jump(to)).err();
        }
        ui.monospace(format!("T+{}", format::elapsed(self.seconds(at))));
        // A run's files hold states at the output's epochs only.
        ui.label(match self.run.sample(at) {
            Some(k) => format!("sample {k}"),
            None => "interpolated".to_owned(),
        });
        ui.separator();
        let playback = &mut self.playback;
        if let Some(text) = self.rate.ui(ui, "rate", format::rate(playback.asked), 90.0) {
            self.refused = match format::parse_rate(&text) {
                Some(rate) => {
                    playback.ask(rate);
                    None
                }
                None => Some(format!("'{text}' is not a rate such as 100x or -10x")),
            };
        }
        ui.label(match (playback.playing, playback.ended(), playback.asked > 0.0) {
            (false, ..) => "paused",
            (true, false, true) => "playing",
            (true, false, false) => "playing in reverse",
            (true, true, true) if self.run.live.is_some() => match self.run.board.progress {
                Progress::Stopped => "at the end: the session ended",
                Progress::Failed(_) => "at the end: the prediction failed",
                _ => "waiting: end of the prediction",
            },
            (true, true, true) => "waiting: end of the run",
            (true, true, false) => "waiting: start of the run",
        });
        ui.separator();
        let events = &self.run.events;
        let here = events.marks[events.at(at)].iter().map(|m| events.name(m.event, m.edge));
        let notes = self.run.body.notes(&self.run.body.at(at));
        let text = here.chain([notes]).collect::<Vec<_>>().join("  |  ");
        ui.add(egui::Label::new(text).truncate());
        asked.into_iter().collect()
    }
}

/// A value that can be typed over.
#[derive(Default)]
struct Field {
    /// What is being typed.
    typed: Option<String>,
}

impl Field {
    /// Shows `value` or what is being typed over it; returns that on Enter. Esc and a click elsewhere drop it.
    fn ui(&mut self, ui: &mut egui::Ui, name: &str, value: String, width: f32) -> Option<String> {
        let label = ui.label(name);
        let mut text = self.typed.take().unwrap_or(value);
        let edit = egui::TextEdit::singleline(&mut text)
            .font(egui::TextStyle::Monospace)
            .desired_width(width);
        let response = ui.add(edit).labelled_by(label.id);
        if response.has_focus() {
            self.typed = Some(text);
            None
        } else {
            let entered = response.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
            entered.then_some(text)
        }
    }
}

/// Opens the native window on `app`, dark theme, and returns when it is closed.
pub fn run(app: App) -> eframe::Result {
    const NAME: &str = "apsis-viewer";
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_app_id(NAME).with_title(NAME),
        ..Default::default()
    };
    eframe::run_native(
        NAME,
        options,
        Box::new(|creation| {
            creation.egui_ctx.set_theme(egui::Theme::Dark);
            let gpu =
                creation.wgpu_render_state.as_ref().ok_or("the window has no graphics device")?;
            app.install(&mut gpu.renderer.write(), (&gpu.device, &gpu.queue, gpu.target_format))?;
            Ok(Box::new(app))
        }),
    )
}
