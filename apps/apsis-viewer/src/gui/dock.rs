//! The panels, tiled around the scene, and the workspaces that keep their layouts (ADR 0059 item 1).
use std::path::PathBuf;

use eframe::egui;
use egui::{Color32, Id, WidgetText};
use egui_tiles::{
    Behavior, Container, Linear, LinearDir, SimplificationOptions, TabState, Tabs, Tile, TileId,
    Tiles, Tree, UiResponse,
};
use serde::{Deserialize, Serialize};

use super::palette::Target;
use super::{Show, TEXT, space_frame};
use crate::quantity::Quantity;

/// A panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Pane {
    Objects,
    Scene,
    Inspector,
    Timeline,
    Plot(Plot),
}

/// What a plot is of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Plot {
    pub quantity: Quantity,
    /// The spacecraft it stays on; `None` for the one selected.
    pub of: Option<usize>,
    /// Whether it shows what the timeline shows.
    pub follows: bool,
}

/// A layout under a name.
#[derive(Clone, PartialEq, Serialize, Deserialize)]
struct Workspace {
    name: String,
    layout: Tree<Pane>,
}

/// The two width rules of ADR 0059 item 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Width {
    /// A side column on each side of the scene.
    Wide,
    /// Both in one, with tabs.
    Merged,
    /// None: they are summoned.
    Narrow,
}

impl Width {
    fn of(points: f32) -> Self {
        if points >= 1600.0 {
            Self::Wide
        } else if points >= 1200.0 {
            Self::Merged
        } else {
            Self::Narrow
        }
    }
}

/// The workspaces that are always there.
const BUILT_IN: [&str; 2] = ["Flight", "Plots"];

pub struct Dock {
    pub tree: Tree<Pane>,
    /// The tree as its workspace has it.
    opened: Tree<Pane>,
    /// The workspace's name.
    pub current: String,
    width: Width,
    /// The second plot of the workspace of plots.
    second: Quantity,
    saved: Vec<Workspace>,
    /// Where they are kept.
    file: Option<PathBuf>,
}

/// `pane` with its own tab.
fn tabbed(tiles: &mut Tiles<Pane>, pane: Pane) -> TileId {
    let pane = tiles.insert_pane(pane);
    tiles.insert_tab_tile(vec![pane])
}

/// `children` side by side or one over the other, each with its share.
fn split(tiles: &mut Tiles<Pane>, dir: LinearDir, children: &[(TileId, f32)]) -> TileId {
    let mut linear = Linear::new(dir, children.iter().map(|c| c.0).collect());
    for (child, share) in children {
        linear.shares.set_share(*child, *share);
    }
    tiles.insert_container(linear)
}

/// The layout of the workspace `name` of [`BUILT_IN`].
fn built_in(name: &str, width: Width, second: Quantity) -> Tree<Pane> {
    let mut tiles = Tiles::default();
    let flight = name == BUILT_IN[0];
    let scene = tabbed(&mut tiles, Pane::Scene);
    let row = match (width, flight) {
        (Width::Wide, true) => {
            let [objects, inspector] =
                [Pane::Objects, Pane::Inspector].map(|pane| tabbed(&mut tiles, pane));
            vec![(objects, 0.12), (scene, 0.66), (inspector, 0.22)]
        }
        (Width::Merged, true) => {
            let both = [Pane::Inspector, Pane::Objects].map(|pane| tiles.insert_pane(pane));
            vec![(scene, 0.70), (tiles.insert_tab_tile(both.to_vec()), 0.30)]
        }
        (Width::Narrow, _) => vec![],
        (_, false) => vec![(scene, 0.74), (tabbed(&mut tiles, Pane::Inspector), 0.26)],
    };
    let top = if row.is_empty() { scene } else { split(&mut tiles, LinearDir::Horizontal, &row) };
    let mut plot = |quantity| {
        let plot = Plot { quantity, of: None, follows: true };
        tabbed(&mut tiles, Pane::Plot(plot))
    };
    let mut rows = vec![(top, if flight { 0.52 } else { 0.38 }), (plot(Quantity::Altitude), 0.15)];
    if !flight {
        rows.push((plot(second), 0.15));
    }
    rows.push((tabbed(&mut tiles, Pane::Timeline), if flight { 0.33 } else { 0.32 }));
    let root = split(&mut tiles, LinearDir::Vertical, &rows);
    Tree::new(Id::unique("dock"), root, tiles)
}

/// The workspaces written in `bytes`.
fn read(bytes: &[u8]) -> Result<Vec<Workspace>, String> {
    let saved: Vec<Workspace> = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
    let whole = |tree: &Tree<Pane>| {
        [Pane::Scene, Pane::Timeline].iter().all(|p| tree.tiles.find_pane(p).is_some())
    };
    let part = saved.iter().find(|w| !whole(&w.layout));
    part.map_or(Ok(()), |w| Err(format!("{} has no scene or no timeline", w.name)))?;
    Ok(saved)
}

impl Dock {
    pub fn new(second: Quantity) -> Self {
        let width = Width::Wide;
        let tree = built_in(BUILT_IN[0], width, second);
        let (opened, current) = (tree.clone(), BUILT_IN[0].to_owned());
        Self { tree, opened, current, width, second, saved: vec![], file: None }
    }

    /// Every workspace's name.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        BUILT_IN.into_iter().chain(self.saved.iter().map(|w| w.name.as_str()))
    }

    /// Whether the layout is no longer the workspace's.
    pub fn changed(&self) -> bool {
        self.tree != self.opened
    }

    /// Whether the workspace on show is one of the user's.
    pub fn own(&self) -> bool {
        self.saved.iter().any(|w| w.name == self.current)
    }

    /// Gives the panels the layout of the workspace `name`.
    pub fn open(&mut self, name: &str) {
        let saved = self.saved.iter().find(|w| w.name == name).map(|w| w.layout.clone());
        self.tree = saved.unwrap_or_else(|| built_in(name, self.width, self.second));
        self.opened = self.tree.clone();
        name.clone_into(&mut self.current);
    }

    /// Lays a workspace that comes with the viewer out anew when the window has become `points` wide, unless the user
    /// has changed it.
    pub fn fit(&mut self, points: f32) {
        let width = Width::of(points);
        if std::mem::replace(&mut self.width, width) != width && !self.own() && !self.changed() {
            self.open(&self.current.clone());
        }
    }

    /// Keeps the layout as the workspace `name`, over an older one of the user's.
    pub fn save(&mut self, name: &str) -> Result<(), String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("a workspace needs a name".to_owned());
        }
        if BUILT_IN.contains(&name) {
            return Err(format!("{name} comes with the viewer: save under another name"));
        }
        self.saved.retain(|w| w.name != name);
        self.saved.push(Workspace { name: name.to_owned(), layout: self.tree.clone() });
        self.open(name);
        self.write()
    }

    /// Forgets the workspace on show, one of the user's, and keeps its layout on the screen.
    pub fn delete(&mut self) -> Result<(), String> {
        self.saved.retain(|w| w.name != self.current);
        BUILT_IN[0].clone_into(&mut self.current);
        self.opened = built_in(&self.current, self.width, self.second);
        self.write()
    }

    fn write(&self) -> Result<(), String> {
        let Some(file) = &self.file else { return Ok(()) };
        let kept = serde_json::to_vec(&self.saved).map_err(|e| e.to_string());
        let made = file.parent().map_or(Ok(()), std::fs::create_dir_all);
        let written = made
            .map_err(|e| e.to_string())
            .and_then(|()| std::fs::write(file, kept?).map_err(|e| e.to_string()));
        written.map_err(|why| format!("the workspaces are not kept in {}: {why}", file.display()))
    }

    /// Reads the workspaces kept in `file`, if there is one, and keeps them there from now on. A file that cannot be
    /// read is left as it is.
    pub fn keep(&mut self, file: PathBuf) -> Result<(), String> {
        let refused = |why: String| format!("cannot read the workspaces {}: {why}", file.display());
        match std::fs::read(&file) {
            Ok(bytes) => self.saved = read(&bytes).map_err(refused)?,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(refused(error.to_string())),
        }
        self.file = Some(file);
        Ok(())
    }

    /// Whether `pane` is on show.
    pub fn shows(&self, pane: Pane) -> bool {
        let tiles = &self.tree.tiles;
        tiles.find_pane(&pane).is_some_and(|id| tiles.is_visible(id))
    }

    /// Dismisses `pane`, or summons it to where it was, or to its side of the scene.
    pub fn toggle(&mut self, pane: Pane) {
        let shown = self.shows(pane);
        if let Some(id) = self.tree.tiles.find_pane(&pane) {
            self.tree.set_visible(id, !shown);
        } else {
            let (after, share) = if pane == Pane::Inspector { (1, 0.38) } else { (0, 0.25) };
            self.insert(pane, Pane::Scene, (LinearDir::Horizontal, after, share));
        }
        if !shown {
            self.tree.make_active(|_, tile| *tile == Tile::Pane(pane));
        }
    }

    /// Opens a plot of `quantity` over the timeline.
    pub fn plot(&mut self, quantity: Quantity) {
        let plot = Pane::Plot(Plot { quantity, of: None, follows: true });
        self.insert(plot, Pane::Timeline, (LinearDir::Vertical, 0, 0.14));
    }

    /// Puts `pane` next to `beside`: in direction `dir`, `after` it or before, with this share of what both take.
    fn insert(&mut self, pane: Pane, beside: Pane, (dir, after, share): (LinearDir, usize, f32)) {
        let tiles = &mut self.tree.tiles;
        let Some(old) = tiles.find_pane(&beside) else { return };
        let new = tabbed(tiles, pane);
        let old = tiles.parent_of(old).unwrap_or(old);
        let parent = tiles.parent_of(old);
        if let Some(Tile::Container(Container::Linear(row))) = parent.and_then(|p| tiles.get_mut(p))
            && row.dir == dir
            && let Some(place) = row.children.iter().position(|child| *child == old)
        {
            // Of the whole row.
            let all: f32 = row.children.iter().map(|child| row.shares[*child]).sum();
            row.children.insert(place + after, new);
            row.shares.set_share(new, all * share / (1.0 - share));
            return;
        }
        let mut both = vec![(old, 1.0 - share)];
        both.insert(1 - after, (new, share));
        both.sort_by_key(|(id, _)| (*id == new) == (after == 1));
        let row = split(tiles, dir, &both);
        match parent.and_then(|p| tiles.get_mut(p)) {
            Some(Tile::Container(parent)) => {
                let _place = parent.replace_child(old, row);
            }
            _ => self.tree.root = Some(row),
        }
    }
}

/// What the panels ask for while they are drawn.
struct Panels<'a> {
    show: &'a mut Show,
    asked: Vec<Target>,
    /// A plot's new settings.
    set: Option<(TileId, Plot)>,
    /// The panel to close.
    closed: Option<TileId>,
}

impl Show {
    /// Draws the panels and returns what was asked for in them.
    pub(super) fn panels(&mut self, ui: &mut egui::Ui) -> Vec<Target> {
        self.dock.fit(ui.ctx().content_rect().width());
        // Out of the way while the panels borrow the rest.
        let mut tree = std::mem::replace(&mut self.dock.tree, Tree::empty(Id::unique("no dock")));
        let mut panels = Panels { show: self, asked: vec![], set: None, closed: None };
        tree.ui(&mut panels, ui);
        let Panels { asked, set, closed, .. } = panels;
        if let Some((id, plot)) = set
            && let Some(Tile::Pane(pane)) = tree.tiles.get_mut(id)
        {
            *pane = Pane::Plot(plot);
        }
        // A plot is gone; another panel keeps its place for when it is summoned.
        if let Some(id) = closed {
            if matches!(tree.tiles.get_pane(&id), Some(Pane::Plot(_))) {
                tree.remove_recursively(id);
            } else {
                tree.set_visible(id, false);
            }
        }
        self.dock.tree = tree;
        asked
    }
}

impl Behavior<Pane> for Panels<'_> {
    fn pane_ui(&mut self, ui: &mut egui::Ui, id: TileId, pane: &mut Pane) -> UiResponse {
        ui.set_clip_rect(ui.max_rect().intersect(ui.clip_rect()));
        ui.visuals_mut().override_text_color = Some(TEXT);
        if *pane == Pane::Scene {
            space_frame(ui).inner_margin(0).show(ui, |ui| self.show.space(ui));
            return UiResponse::None;
        }
        let frame = egui::Frame::new().inner_margin(egui::Margin::symmetric(8, 4));
        frame.fill(ui.visuals().panel_fill).show(ui, |ui| {
            match pane {
                Pane::Objects => self.asked.extend(self.show.tree(ui)),
                Pane::Inspector => self.asked.extend(self.show.inspector(ui)),
                Pane::Timeline => self.show.timeline(ui),
                Pane::Plot(plot) => self.show.plot(ui, id, *plot),
                Pane::Scene => {}
            }
            ui.take_available_space();
        });
        UiResponse::None
    }

    fn tab_title_for_pane(&mut self, pane: &Pane) -> WidgetText {
        match pane {
            Pane::Objects => "OBJECTS".into(),
            Pane::Scene => "SCENE".into(),
            Pane::Inspector => "INSPECTOR".into(),
            Pane::Timeline => "TIMELINE".into(),
            Pane::Plot(plot) => self.show.plot_title(plot).into(),
        }
    }

    fn top_bar_right_ui(
        &mut self,
        tiles: &Tiles<Pane>,
        ui: &mut egui::Ui,
        _: TileId,
        tabs: &Tabs,
        _: &mut f32,
    ) {
        ui.visuals_mut().override_text_color = Some(TEXT);
        let Some(id) = tabs.active else { return };
        ui.add_space(8.0);
        match tiles.get_pane(&id) {
            Some(Pane::Timeline) => self.asked.extend(self.show.timeline_bar(ui)),
            Some(Pane::Plot(plot)) => {
                if let Some(plot) = self.show.plot_bar(ui, *plot) {
                    self.set = Some((id, plot));
                }
            }
            _ => {}
        }
    }

    /// The scene and the timeline are always there.
    fn is_tab_closable(&self, tiles: &Tiles<Pane>, id: TileId) -> bool {
        !matches!(tiles.get_pane(&id), None | Some(Pane::Scene | Pane::Timeline))
    }

    /// Closed after all are drawn, as the layout under way counts on the panel.
    fn on_tab_close(&mut self, _: &mut Tiles<Pane>, id: TileId) -> bool {
        self.closed = Some(id);
        false
    }

    fn simplification_options(&self) -> SimplificationOptions {
        SimplificationOptions { all_panes_must_have_tabs: true, ..Default::default() }
    }

    fn tab_bar_height(&self, _: &egui::Style) -> f32 {
        22.0
    }

    fn gap_width(&self, _: &egui::Style) -> f32 {
        3.0
    }

    fn min_size(&self) -> f32 {
        60.0
    }

    fn tab_text_color(
        &self,
        _: &egui::Visuals,
        _: &Tiles<Pane>,
        _: TileId,
        state: &TabState,
    ) -> Color32 {
        if state.active { Color32::WHITE } else { TEXT }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_workspace_saved_and_read_again_is_the_same_layout_exactly() {
        let mut dock = Dock::new(Quantity::Energy);
        dock.plot(Quantity::Range(1));
        dock.toggle(Pane::Objects);
        // A share that no decimal has.
        let root = dock.tree.root.expect("a root");
        let Some(Tile::Container(Container::Linear(rows))) = dock.tree.tiles.get_mut(root) else {
            panic!("rows")
        };
        rows.shares.set_share(rows.children[0], 1.0 / 3.0);
        assert!(dock.changed());
        dock.save(" mine ").expect("saves");
        let layout = dock.tree.clone();
        assert!(!dock.changed() && dock.current == "mine");
        dock.open("Flight");
        assert_ne!(dock.tree, layout);
        dock.open("mine");
        assert_eq!(dock.tree, layout);

        let bytes = serde_json::to_vec(&dock.saved).expect("writes");
        assert_eq!(read(&bytes).expect("reads")[0].layout, layout);
        dock.delete().expect("deletes");
        assert!(dock.tree == layout && dock.names().eq(BUILT_IN));
        assert!(dock.save("Flight").is_err() && dock.save(" ").is_err());
    }

    #[test]
    fn a_workspace_without_a_scene_is_refused() {
        let layout = Tree::new_tabs(Id::unique("bare"), vec![Pane::Timeline]);
        let bare = [Workspace { name: "bare".into(), layout }];
        let error = read(&serde_json::to_vec(&bare).expect("writes")).err();
        assert_eq!(error.as_deref(), Some("bare has no scene or no timeline"));
    }

    #[test]
    fn the_side_columns_go_by_the_width_unless_the_layout_was_changed() {
        let mut dock = Dock::new(Quantity::Speed);
        for (width, objects, inspector) in
            [(1599.0, true, true), (1199.0, false, false), (1600.0, true, true)]
        {
            dock.fit(width);
            assert_eq!(
                (dock.shows(Pane::Objects), dock.shows(Pane::Inspector)),
                (objects, inspector)
            );
        }
        dock.fit(1000.0);
        dock.toggle(Pane::Inspector);
        assert!(dock.shows(Pane::Inspector));
        let own = dock.tree.clone();
        dock.fit(1700.0);
        assert_eq!(dock.tree, own);
        // Every summoned panel is in the tree once.
        dock.toggle(Pane::Inspector);
        dock.toggle(Pane::Inspector);
        assert_eq!(dock.tree, own);
    }
}
