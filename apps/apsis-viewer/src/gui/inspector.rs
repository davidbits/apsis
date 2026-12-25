//! The inspector: every value of the selection at the cursor, with its unit, copied exactly (ADR 0059 item 5).
use eframe::egui;
use egui::{Align, Color32, Event, Layout, RichText, vec2};

use super::palette::Target;
use super::{CAUTION, DIM, Show, TEXT, craft_color};
use crate::inspect::{Field, Value, inspect};
use crate::objects::Object;

/// Of the names, of the units and of the two buttons, points.
const NAME: f32 = 136.0;
const UNIT: f32 = 46.0;
const BUTTONS: f32 = 90.0;
const ROW: f32 = 20.0;

/// Why nothing can be typed over a value of a finished run, and of a session's.
const NO_DRAFT: [&str; 2] = [
    "recorded: a change is a draft, a branch the engine computes, and a finished run has none",
    "computed by the engine: a change is a draft, which this viewer cannot make yet",
];

/// `text` at the left of a place `width` points wide, cut to it.
fn cell(ui: &mut egui::Ui, width: f32, text: RichText) -> egui::Response {
    let layout = Layout::left_to_right(Align::Center);
    ui.allocate_ui_with_layout(vec2(width, ROW), layout, |ui| {
        ui.set_min_width(width);
        ui.add(egui::Label::new(text).truncate())
    })
    .inner
}

impl Show {
    /// Draws the inspector and returns what is asked for in it.
    pub(super) fn inspector(&mut self, ui: &mut egui::Ui) -> Option<Target> {
        let (object, at) = (self.selected, self.playback.at);
        let mut asked = None;
        ui.horizontal(|ui| {
            let color = object.craft().map_or(TEXT, craft_color);
            ui.label(RichText::new(self.objects.name(object)).color(color).strong().size(15.0));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui.button("Look at").clicked() {
                    asked = Some(Target::Focus(object.focus()));
                }
            });
        });
        let k = self.run.until(at) - 1;
        ui.label(match self.run.sample(at) {
            Some(k) => format!("at the cursor: sample {k}, {}", self.run.says(at)),
            None if self.run.live.is_some() => format!("at the cursor: {}", self.run.says(at)),
            None => format!("at the cursor: interpolated, samples {k} to {}", k + 1),
        });
        ui.add_space(2.0);

        let sections = inspect(&self.run, object, at, &self.run.at(at));
        let area = egui::ScrollArea::vertical().auto_shrink(false);
        area.show(ui, |ui| {
            ui.spacing_mut().item_spacing = vec2(4.0, 0.0);
            // Taken once: a row that is too wide would widen the next.
            let width = ui.available_width();
            for section in &sections {
                ui.add_space(4.0);
                ui.strong(section.title);
                for field in &section.fields {
                    asked = self.field(ui, width, object, field).or(asked.take());
                }
            }
            ui.add_space(8.0);
            ui.label(RichText::new(NO_DRAFT[usize::from(self.run.live.is_some())]).color(DIM));
        });
        asked
    }

    fn field(
        &mut self,
        ui: &mut egui::Ui,
        width: f32,
        object: Object,
        field: &Field,
    ) -> Option<Target> {
        let (shown, unit) = field.value.shown();
        if let Value::Text(_) = field.value {
            ui.horizontal_top(|ui| {
                cell(ui, NAME, RichText::new(&field.name).color(DIM));
                ui.add_space(4.0);
                ui.vertical(|ui| {
                    ui.set_max_width(width - NAME - 12.0);
                    ui.add_space(2.0);
                    ui.add(egui::Label::new(shown).wrap());
                });
            });
            return None;
        }
        let mut asked = None;
        let (mut refused, mut focused) = (false, false);
        ui.horizontal(|ui| {
            let name = cell(ui, NAME, RichText::new(&field.name).color(DIM));
            let mut text = shown.clone();
            // The buttons give way before a digit does: a number cut short reads as another.
            let font = egui::TextStyle::Monospace.resolve(ui.style());
            let digit = ui.fonts_mut(|fonts| fonts.glyph_width(&font, '0'));
            let whole = digit * (shown.chars().count() + 1) as f32 + 4.0;
            let width = (width - NAME - UNIT - BUTTONS - 16.0).max(whole);
            let edit = egui::TextEdit::singleline(&mut text)
                .font(egui::TextStyle::Monospace)
                .align(egui::Align2::RIGHT_CENTER)
                .margin(vec2(2.0, 1.0))
                .desired_width(width);
            let id = ui.make_persistent_id((&field.name, "value"));
            let edit = ui.add(edit.id(id)).labelled_by(name.id);
            focused = edit.has_focus();
            if focused {
                // After the edit's own, which has the digits shown.
                if ui.input(|i| i.events.contains(&Event::Copy)) {
                    ui.ctx().copy_text(field.value.exact());
                }
                refused = text != shown;
            }
            cell(ui, UNIT, RichText::new(unit));
            if ui.small_button("copy").on_hover_text(field.value.exact()).clicked() {
                ui.ctx().copy_text(field.value.exact());
            }
            if let Some(quantity) = field.plot
                && ui.small_button("plot").clicked()
            {
                asked = Some(Target::Plot(quantity));
            }
        });
        let own = (object, field.name.clone());
        let noted = self.typed.as_ref() == Some(&own);
        if refused {
            self.typed = Some(own);
        } else if noted && !focused {
            self.typed = None;
        }
        if refused || noted && focused {
            let why = RichText::new(NO_DRAFT[usize::from(self.run.live.is_some())])
                .color(Color32::BLACK)
                .background_color(CAUTION);
            ui.add(egui::Label::new(why).wrap());
        }
        asked
    }
}
