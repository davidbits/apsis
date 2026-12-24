//! The viewer's window: the status strip, the timeline bar and the space viewport (ADR 0059, step 1).
use eframe::egui;

pub mod picture;

/// The viewer's interface; no run can be loaded into it yet.
#[derive(Default)]
pub struct App {}

impl App {
    /// An interface with no run loaded.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Lays out one frame in the current pass of `ctx`.
    ///
    /// # Panics
    /// Inside [`egui::Context::run_ui`] or [`egui::Context::root_ui`], which already hold the root `Ui`.
    pub fn ui(&mut self, ctx: &egui::Context) {
        ctx.root_ui(regions);
    }
}

impl eframe::App for App {
    // eframe lends its root `Ui` here, so `App::ui`, which borrows it from the context, would panic.
    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        regions(ui);
    }
}

fn regions(ui: &mut egui::Ui) {
    egui::Panel::top("status").show(ui, |ui| ui.label("no run loaded: no epoch or rate"));
    egui::Panel::bottom("timeline").show(ui, |ui| ui.label("no run loaded: no time span"));
    // ADR 0059: dark grey panels, black space.
    let space = egui::Frame::central_panel(ui.style()).fill(egui::Color32::BLACK);
    egui::CentralPanel::default()
        .frame(space)
        .show(ui, |ui| ui.label("no run loaded: nothing to draw"));
}

/// Opens the native window, dark theme, and returns when it is closed.
pub fn run() -> eframe::Result {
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
            Ok(Box::new(App::new()))
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    type Shapes = Vec<egui::epaint::ClippedShape>;

    fn shapes(mut output: egui::FullOutput) -> Shapes {
        let shapes = std::mem::take(&mut output.shapes);
        output.drop_without_applying_deltas();
        shapes
    }

    /// A frame as the window runs it, through [`eframe::App`].
    fn window_frame() -> Shapes {
        let (mut app, mut window) = (App::new(), eframe::Frame::_new_kittest());
        shapes(egui::Context::default().run_ui(egui::RawInput::default(), |ui| {
            eframe::App::ui(&mut app, ui, &mut window);
        }))
    }

    fn context_frame() -> Shapes {
        let mut app = App::new();
        shapes(egui::Context::default().run_pass(egui::RawInput::default(), |ctx| {
            app.ui(ctx);
        }))
    }

    #[test]
    fn a_frame_of_a_new_app_has_shapes() {
        assert_ne!(window_frame().len(), 0);
    }

    #[test]
    fn each_region_paints_what_is_absent_and_why() {
        for frame in [window_frame(), context_frame()] {
            let painted: Vec<String> = frame
                .into_iter()
                .filter_map(|clipped| match clipped.shape {
                    egui::Shape::Text(text) => Some(text.galley.text().to_owned()),
                    _ => None,
                })
                .collect();
            for line in [
                "no run loaded: no epoch or rate",
                "no run loaded: no time span",
                "no run loaded: nothing to draw",
            ] {
                assert!(painted.iter().any(|text| text == line), "{line}: {painted:?}");
            }
        }
    }
}
