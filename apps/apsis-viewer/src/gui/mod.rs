//! The viewer's window: the status strip, the timeline and the space viewport (ADR 0059, step 1).
use std::time::Duration;

use eframe::{egui, egui_wgpu, wgpu};
use egui::{Color32, Key, RichText};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;

use crate::camera::{Camera, FOV, Focus};
use crate::cursor::Playback;
use crate::format;
use crate::recording::Recording;
use crate::track::{self, Track};

pub mod picture;
mod render;
mod space;
mod timeline;

/// At least 7:1 on the panels and on space (ADR 0059 item 5).
const TEXT: Color32 = Color32::from_gray(200);
/// Told apart by hue, and none is a red or an amber: those are warnings and cautions (ADR 0059 item 5).
const CRAFT: [Color32; 6] = [
    Color32::from_rgb(90, 205, 255),
    Color32::from_rgb(255, 150, 225),
    Color32::from_rgb(150, 235, 120),
    Color32::from_rgb(185, 160, 255),
    Color32::from_rgb(230, 235, 240),
    Color32::from_rgb(70, 225, 190),
];

/// The colour of spacecraft `id`; past six they repeat, and the labels tell them apart.
fn craft_color(id: usize) -> Color32 {
    CRAFT[id % CRAFT.len()]
}

/// What a key or a button asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Command {
    PlayPause,
    Reverse,
    /// The asked rate times this.
    Faster(f64),
    /// The asked rate divided by this.
    Slower(f64),
    /// To the sample before.
    Back,
    /// To the sample after.
    Forward,
    /// The camera goes on to the next object.
    Follow,
}

impl Command {
    /// The command of a key; one that toggles does not repeat while the key is held.
    fn of(key: Key, shift: bool, repeat: bool) -> Option<Self> {
        let factor = if shift { 2.0 } else { 10.0 };
        match key {
            Key::L => Some(Self::Faster(factor)),
            Key::K => Some(Self::Slower(factor)),
            Key::Comma => Some(Self::Back),
            Key::Period => Some(Self::Forward),
            Key::Space if !repeat => Some(Self::PlayPause),
            Key::J if !repeat => Some(Self::Reverse),
            Key::F if !repeat => Some(Self::Follow),
            _ => None,
        }
    }
}

/// Where the camera is to start, each part from the default when absent.
#[derive(Clone, Copy, Debug, Default)]
pub struct Aim {
    /// What it looks at.
    pub focus: Option<Focus>,
    /// From the focus, m.
    pub distance: Option<f64>,
    /// Of the eye about the frame's z axis from x, rad.
    pub yaw: Option<f64>,
    /// Of the eye above the frame's xy plane, rad.
    pub pitch: Option<f64>,
}

/// A run on show.
struct Show {
    run: Recording,
    tracks: Vec<Track>,
    /// Of the farthest vertex from the frame's centre, m.
    extent: f64,
    playback: Playback,
    camera: Camera,
    epoch: Field,
    rate: Field,
    /// Why the text typed last was refused.
    refused: Option<String>,
}

/// The viewer's interface.
#[derive(Default)]
pub struct App {
    show: Option<Show>,
}

impl App {
    /// An interface with no run loaded.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An interface showing `run`, paused at `at`, or the nearer end of the run.
    #[must_use]
    pub fn open(run: Recording, at: Epoch, aim: Aim) -> Self {
        let tracks = track::tracks(&run);
        let extent = tracks.iter().map(Track::extent).fold(0.0, f64::max);
        let mut playback = Playback::new(run.span());
        playback.seek(at);
        let mut show = Show {
            camera: Camera::towards(Focus::Body, &Vector3::x(), 0.0),
            run,
            tracks,
            extent,
            playback,
            epoch: Field::default(),
            rate: Field::default(),
            refused: None,
        };
        show.look_at(aim.focus.unwrap_or(Focus::Body));
        let camera = &mut show.camera;
        if let Some(distance) = aim.distance {
            camera.distance = distance;
        }
        camera.orbit(
            aim.yaw.map_or(0.0, |yaw| yaw - camera.yaw),
            aim.pitch.map_or(0.0, |pitch| pitch - camera.pitch),
        );
        show.camera.zoom(1.0, show.radius());
        Self { show: Some(show) }
    }

    /// Prepares `renderer`, egui's, to draw the run in a pass with colours in `format`; without it the viewport has
    /// markers and labels only. Refuses a colour map that does not decode.
    pub fn install(
        &self,
        renderer: &mut egui_wgpu::Renderer,
        gpu: (&wgpu::Device, &wgpu::Queue, wgpu::TextureFormat),
    ) -> Result<(), image::ImageError> {
        let Some(Show { run, tracks, .. }) = &self.show else { return Ok(()) };
        let map = run.body.map.as_deref().ok().map(render::decode).transpose()?;
        render::install(renderer, gpu, (tracks, run.body.radii, map));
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
    fn ui(&mut self, ui: &mut egui::Ui) {
        for command in commands(ui.ctx()) {
            self.obey(command);
        }
        self.playback.advance(Duration::from_secs_f32(ui.input(|i| i.stable_dt)));
        if self.playback.rate() != 0.0 {
            ui.ctx().request_repaint();
        }
        egui::Panel::top("status").show(ui, |ui| ui.horizontal_wrapped(|ui| self.strip(ui)));
        let asked = egui::Panel::bottom("timeline").show(ui, |ui| self.timeline(ui)).inner;
        egui::CentralPanel::default()
            .frame(space_frame(ui).inner_margin(0))
            .show(ui, |ui| self.space(ui));
        if let Some(command) = asked {
            self.obey(command);
            ui.ctx().request_repaint();
        }
    }

    fn obey(&mut self, command: Command) {
        let playback = &mut self.playback;
        match command {
            Command::PlayPause => playback.playing = !playback.playing,
            Command::Reverse => playback.ask(-playback.asked),
            Command::Faster(factor) => playback.ask(playback.asked * factor),
            Command::Slower(factor) => playback.ask(playback.asked / factor),
            Command::Back | Command::Forward => {
                playback.playing = false;
                playback.seek(self.run.step(playback.at, command == Command::Back));
            }
            Command::Follow => self.look_at(match self.camera.focus {
                Focus::Body => Focus::Craft(0),
                Focus::Craft(id) if id + 1 < self.run.names.len() => Focus::Craft(id + 1),
                Focus::Craft(_) => Focus::Body,
            }),
        }
    }

    /// Of the central body, m; zero for one of unknown size.
    fn radius(&self) -> f64 {
        self.run.body.radii.map_or(0.0, |r| r.max())
    }

    /// Puts the camera on `focus` from where it is well seen: a body with every track around it, from between the
    /// first spacecraft and the Sun; a spacecraft from above and beside its orbit.
    fn look_at(&mut self, focus: Focus) {
        let at = self.playback.at;
        let craft = self.run.at(at);
        let of = |id: usize| {
            let unit = |v: Vector3<f64>| v.try_normalize(0.0).unwrap_or_default();
            let (up, normal) =
                (unit(craft[id].position), craft[id].position.cross(&craft[id].velocity));
            (up, unit(normal))
        };
        let (direction, distance) = match focus {
            Focus::Body => {
                let (up, normal) = of(0);
                let sun = self.run.body.at(at).sun.unwrap_or_default();
                let reach = self.extent.max(self.radius()) * 1.1;
                (up + sun + normal * 0.5, reach / (FOV / 2.0).sin())
            }
            Focus::Craft(id) => {
                let (up, normal) = of(id);
                (up + normal, craft[id].position.norm() * 0.1)
            }
        };
        self.camera = Camera::towards(focus, &direction, distance);
        self.camera.zoom(1.0, self.radius());
    }

    fn focus_name(&self) -> &str {
        match self.camera.focus {
            Focus::Body => &self.run.body.name,
            Focus::Craft(id) => &self.run.names[id],
        }
    }

    /// Simulated seconds from the run's start to `at`.
    fn seconds(&self, at: Epoch) -> f64 {
        (at - self.playback.span.0).to_seconds()
    }

    fn strip(&mut self, ui: &mut egui::Ui) {
        ui.strong(&self.run.name);
        ui.separator();
        ui.label("RECORDED");
        ui.separator();
        let at = self.playback.at;
        if let Some(text) = self.epoch.ui(ui, "UTC", format::utc(at), 200.0) {
            let (start, end) = self.playback.span;
            self.refused = match format::parse_utc(&text) {
                // What is shown is rounded, so an end typed as shown may be past the end itself.
                Some(to)
                    if to >= start - 1 * Unit::Millisecond && to <= end + 1 * Unit::Millisecond =>
                {
                    self.playback.seek(to);
                    None
                }
                Some(_) => Some(format!("{text} is outside the run")),
                None => Some(format!("'{text}' is not an epoch such as {}", format::utc(at))),
            };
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
            (true, true, true) => "waiting: end of the run",
            (true, true, false) => "waiting: start of the run",
        });
        ui.separator();
        ui.label(self.run.body.notes(&self.run.body.at(playback.at)));
        if let Some(why) = &self.refused {
            ui.separator();
            ui.label(RichText::new(why).color(Color32::BLACK).background_color(CAUTION));
        }
    }
}

/// The plate behind a caution.
const CAUTION: Color32 = Color32::from_rgb(255, 190, 60);

/// The commands of the keys pressed since the last frame, none while text is typed. They are taken from the input, so
/// that Space does not also press a button.
fn commands(ctx: &egui::Context) -> Vec<Command> {
    if ctx.text_edit_focused() {
        return vec![];
    }
    let mut commands = vec![];
    ctx.input_mut(|input| {
        input.events.retain(|event| match event {
            egui::Event::Key { key, pressed: true, repeat, modifiers, .. }
                if !modifiers.command && !modifiers.ctrl && !modifiers.alt =>
            {
                let command = Command::of(*key, modifiers.shift, *repeat);
                commands.extend(command);
                command.is_none()
            }
            _ => true,
        });
    });
    commands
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
