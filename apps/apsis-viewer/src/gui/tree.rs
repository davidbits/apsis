//! The object and branch tree (ADR 0059 item 8).
use eframe::egui;
use egui::{Color32, RichText, vec2};

use super::palette::Target;
use super::{DIM, Show, craft_color};
use crate::objects::Object;

/// A row's height, points.
const ROW: f32 = 20.0;

impl Show {
    /// Draws the tree and returns what is chosen in it.
    pub(super) fn tree(&mut self, ui: &mut egui::Ui) -> Option<Target> {
        egui::Panel::bottom("branches").frame(egui::Frame::new()).show(ui, |ui| {
            ui.add_space(4.0);
            ui.strong("BRANCHES");
            let live = self.run.live.is_some();
            ui.label(if live { "* plan (live)" } else { "* plan (recorded)" });
            let none = if live {
                "No draft: this viewer cannot make one yet."
            } else {
                "A finished run has no draft: a draft is a branch the engine computes, shown \
                 beside the plan."
            };
            ui.label(RichText::new(none).color(DIM));
        });
        let label = ui.label(RichText::new("Filter").color(DIM));
        let edit = egui::TextEdit::singleline(&mut self.filter).hint_text("name or part");
        let edit = ui.add(edit.desired_width(f32::INFINITY)).labelled_by(label.id);
        if edit.changed() {
            self.rows_shown = None;
        }
        let rows = self
            .rows_shown
            .take()
            .unwrap_or_else(|| self.objects.shown(&self.filter, &self.closed));
        let chosen = self.rows(ui, &rows, edit.changed());
        if rows.is_empty() {
            ui.label(format!("nothing in this run is called '{}'", self.filter));
        }
        self.rows_shown = Some(rows);
        let object = self.objects.rows[chosen?.0].object;
        if chosen.is_some_and(|c| c.1) {
            if !self.closed.remove(&object) {
                self.closed.insert(object);
            }
            self.rows_shown = None;
            return None;
        }
        Some(Target::Select(object))
    }

    /// The rows in sight, from the first when they are `found` anew; returns the one clicked, and whether it was its
    /// arrow.
    fn rows(&mut self, ui: &mut egui::Ui, rows: &[usize], found: bool) -> Option<(usize, bool)> {
        ui.spacing_mut().item_spacing.y = 0.0;
        let mut area = egui::ScrollArea::vertical().auto_shrink(false);
        let height = ui.available_height();
        if found {
            area = area.vertical_scroll_offset(0.0);
        } else if std::mem::take(&mut self.reveal)
            && let Some(k) = rows.iter().position(|k| self.objects.rows[*k].object == self.selected)
        {
            // Only when it is out of sight, so that a click does not move the rows.
            let top = k as f32 * ROW;
            if top < self.tree_top || top + ROW > self.tree_top + height {
                area = area.vertical_scroll_offset((top - height / 2.0).max(0.0));
            }
        }
        let mut clicked = None;
        let out = area.show_rows(ui, ROW, rows.len(), |ui, range| {
            for k in &rows[range] {
                ui.allocate_ui(vec2(ui.available_width(), ROW), |ui| {
                    let hit = ui.horizontal(|ui| self.row(ui, *k)).inner;
                    clicked = hit.map(|arrow| (*k, arrow)).or(clicked);
                });
            }
        });
        self.tree_top = out.state.clamped_offset().y;
        clicked
    }

    /// Row `k` of the objects; says when it is clicked, and whether on its arrow.
    fn row(&self, ui: &mut egui::Ui, k: usize) -> Option<bool> {
        let row = &self.objects.rows[k];
        ui.spacing_mut().item_spacing.x = 2.0;
        ui.add_space(12.0 * self.objects.depth(k) as f32);
        let mut clicked = None;
        let arrow = vec2(14.0, ROW - 2.0);
        if row.parted && self.filter.trim().is_empty() {
            let open = !self.closed.contains(&row.object);
            let (_, arrow) = ui.allocate_exact_size(arrow, egui::Sense::click());
            let does = if open { "close" } else { "open" };
            arrow.widget_info(|| {
                let name = format!("{does} {}", row.name);
                egui::WidgetInfo::labeled(egui::Role::Button, true, name)
            });
            egui::collapsing_header::paint_default_icon(ui, f32::from(u8::from(open)), &arrow);
            clicked = arrow.clicked().then_some(true);
        } else {
            ui.allocate_exact_size(arrow, egui::Sense::hover());
        }
        let selected = row.object == self.selected;
        let color = match row.object {
            _ if selected => Color32::WHITE,
            Object::Craft(id) => craft_color(id),
            _ => super::TEXT,
        };
        let button = egui::Button::selectable(selected, RichText::new(&row.name).color(color))
            .right_text(RichText::new(row.kind).color(DIM).size(11.0))
            .min_size(vec2(ui.available_width(), ROW - 2.0));
        let button = ui.add(button.truncate());
        clicked.or(button.clicked().then_some(false))
    }
}
