//! The panels, tiled around the scene, and the workspaces that keep their layouts (ADR 0059 item 1).
use std::io::{self, Write as _};
use std::path::{Path, PathBuf};

use eframe::egui;
use egui::{Color32, Id, WidgetText};
use egui_tiles::{
    Behavior, Container, Linear, LinearDir, SimplificationOptions, TabState, Tabs, Tile, TileId,
    Tiles, Tree, UiResponse,
};
use serde::{Deserialize, Serialize};

use super::palette::Target;
use super::space::Sight;
use super::{Show, TEXT, VIEWS, space_frame};
use crate::quantity::Quantity;

/// A panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Pane {
    Objects,
    Scene,
    Inspector,
    Timeline,
    Plot(Plot),
    /// A viewport beside the first, by its number from 1 on.
    View(usize),
    Map,
    Margins,
    Alerts,
}

impl Pane {
    /// Of viewport `k`.
    pub fn view(k: usize) -> Self {
        if k == 0 { Self::Scene } else { Self::View(k) }
    }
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
    /// How each viewport looked at the run.
    #[serde(default)]
    views: Vec<Sight>,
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
const BUILT_IN: [&str; 4] = ["Flight", "Plots", "Ground", "Twin"];
/// Of them the one that a session is opened in.
const LIVE: &str = BUILT_IN[3];

pub struct Dock {
    pub tree: Tree<Pane>,
    /// The tree as its workspace has it.
    opened: Tree<Pane>,
    /// The workspace's name.
    pub current: String,
    width: Width,
    /// The second plot of the workspace of plots.
    second: Quantity,
    /// The viewports in the tree when the panels were last drawn, as they borrow it then.
    pub shown: Vec<usize>,
    saved: Vec<Workspace>,
    /// Where they are kept, or why they are not; `None` when nobody asked.
    file: Option<Result<PathBuf, String>>,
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

/// The layout of the workspace `name` of [`BUILT_IN`]. In each the scene has half of the window (ADR 0059 item 1).
fn built_in(name: &str, width: Width, second: Quantity) -> Tree<Pane> {
    let mut tiles = Tiles::default();
    let scene = tabbed(&mut tiles, Pane::Scene);
    let mut rows = if name == BUILT_IN[1] {
        let [altitude, second] = [Quantity::Altitude, second].map(|quantity| {
            tabbed(&mut tiles, Pane::Plot(Plot { quantity, of: None, follows: true }))
        });
        vec![(scene, 0.585), (altitude, 0.13), (second, 0.13)]
    } else if name == BUILT_IN[2] {
        let map = tabbed(&mut tiles, Pane::Map);
        if width == Width::Narrow {
            vec![(scene, 0.585), (map, 0.26)]
        } else {
            let row = [(map, 0.31), (scene, 0.69)];
            vec![(split(&mut tiles, LinearDir::Horizontal, &row), 0.82)]
        }
    } else if name == LIVE {
        let [margins, alerts] = [Pane::Margins, Pane::Alerts].map(|pane| tabbed(&mut tiles, pane));
        if width == Width::Narrow {
            let row = [(margins, 0.5), (alerts, 0.5)];
            vec![(scene, 0.56), (split(&mut tiles, LinearDir::Horizontal, &row), 0.24)]
        } else {
            let column = [(margins, 0.35), (alerts, 0.65)];
            let column = split(&mut tiles, LinearDir::Vertical, &column);
            let row = [(scene, 0.67), (column, 0.33)];
            vec![(split(&mut tiles, LinearDir::Horizontal, &row), 0.75)]
        }
    } else if width == Width::Narrow {
        vec![(scene, 0.835)]
    } else {
        let row = if width == Width::Wide {
            let [objects, inspector] =
                [Pane::Objects, Pane::Inspector].map(|pane| tabbed(&mut tiles, pane));
            vec![(objects, 0.105), (scene, 0.655), (inspector, 0.24)]
        } else {
            let both = [Pane::Inspector, Pane::Objects].map(|pane| tiles.insert_pane(pane));
            vec![(scene, 0.72), (tiles.insert_tab_tile(both.to_vec()), 0.28)]
        };
        vec![(split(&mut tiles, LinearDir::Horizontal, &row), 0.835)]
    };
    let rest = 1.0 - rows.iter().map(|row| row.1).sum::<f32>();
    rows.push((tabbed(&mut tiles, Pane::Timeline), rest));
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
    let known = |pane: &Pane| !matches!(pane, Pane::View(k) if !(1..VIEWS).contains(k));
    let strange = saved.iter().find(|w| {
        let mut panes = w.layout.tiles.tiles().filter_map(|t| match t {
            Tile::Pane(pane) => Some(pane),
            Tile::Container(_) => None,
        });
        w.views.len() > VIEWS || !panes.all(known)
    });
    let refused = |w: &Workspace| Err(format!("{} has over {VIEWS} viewports", w.name));
    strange.map_or(Ok(()), refused)?;
    Ok(saved)
}

/// Puts `bytes` in `file` whole or not at all: a write that is cut short leaves what was there.
fn replace(file: &Path, bytes: &[u8]) -> io::Result<()> {
    // A link stays one: what it leads to is replaced.
    let file = file.canonicalize().unwrap_or_else(|_| file.to_owned());
    let dir = file.parent().filter(|dir| !dir.as_os_str().is_empty()).unwrap_or(Path::new("."));
    std::fs::create_dir_all(dir)?;
    let mut new = tempfile::NamedTempFile::new_in(dir)?;
    new.write_all(bytes)?;
    new.as_file().sync_all()?;
    new.persist(file)?;
    Ok(())
}

impl Dock {
    /// The panels of a session, if it is `live`, or of a finished run.
    pub fn new(second: Quantity, live: bool) -> Self {
        let width = Width::Wide;
        let name = if live { LIVE } else { BUILT_IN[0] };
        let tree = built_in(name, width, second);
        let (opened, current) = (tree.clone(), name.to_owned());
        Self { tree, opened, current, width, second, shown: vec![0], saved: vec![], file: None }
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

    /// Gives the panels the layout of the workspace `name`; returns how the viewports looked at the run in it, if it is
    /// one of the user's.
    pub fn open(&mut self, name: &str) -> Vec<Sight> {
        let saved = self.saved.iter().find(|w| w.name == name).cloned();
        let views = saved.as_ref().map_or(vec![], |w| w.views.clone());
        self.tree = saved.map_or_else(|| built_in(name, self.width, self.second), |w| w.layout);
        self.opened = self.tree.clone();
        name.clone_into(&mut self.current);
        views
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
    pub fn save(&mut self, name: &str, views: Vec<Sight>) -> Result<(), String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("a workspace needs a name".to_owned());
        }
        if BUILT_IN.contains(&name) {
            return Err(format!("{name} comes with the viewer: save under another name"));
        }
        self.saved.retain(|w| w.name != name);
        self.saved.push(Workspace { name: name.to_owned(), layout: self.tree.clone(), views });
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
        let file = match &self.file {
            None => return Ok(()),
            Some(Err(why)) => return Err(format!("the workspaces are not kept: {why}")),
            Some(Ok(file)) => file,
        };
        let kept = serde_json::to_vec(&self.saved).map_err(io::Error::from);
        let written = kept.and_then(|kept| replace(file, &kept));
        written.map_err(|why| format!("the workspaces are not kept in {}: {why}", file.display()))
    }

    /// Reads the workspaces kept in `file`, if there is one, and keeps them there from now on. A file that cannot be
    /// read is left as it is, and nothing is kept.
    pub fn keep(&mut self, file: PathBuf) -> Result<(), String> {
        let saved = match std::fs::read(&file) {
            Ok(bytes) => read(&bytes),
            Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(vec![]),
            Err(error) => Err(error.to_string()),
        };
        let refused = |why| format!("cannot read the workspaces {}: {why}", file.display());
        let kept = saved.map(|saved| self.saved = saved).map_err(refused);
        self.file = Some(kept.clone().map(|()| file));
        kept
    }

    /// Whether `pane` is on show: not dismissed, and not behind another's tab.
    pub fn shows(&self, pane: Pane) -> bool {
        let id = self.tree.tiles.find_pane(&pane);
        id.is_some_and(|id| self.tree.active_tiles().contains(&id))
    }

    /// Dismisses `pane` when it is on show, or brings it forward, to where it was, or to its side of the scene.
    pub fn toggle(&mut self, pane: Pane) {
        let shown = self.shows(pane);
        if let Some(id) = self.tree.tiles.find_pane(&pane) {
            self.tree.set_visible(id, !shown);
        } else {
            let (after, share) = match pane {
                Pane::Inspector | Pane::Margins | Pane::Alerts => (1, 0.38),
                Pane::Map => (0, 0.5),
                _ => (0, 0.25),
            };
            self.insert(pane, Pane::Scene, (LinearDir::Horizontal, after, share));
        }
        if !shown {
            self.tree.make_active(|_, tile| *tile == Tile::Pane(pane));
        }
    }

    /// Opens another viewport beside viewport `beside`, and returns its number; `None` when all are open.
    pub fn viewport(&mut self, beside: usize) -> Option<usize> {
        let k = (1..VIEWS).find(|k| self.tree.tiles.find_pane(&Pane::View(*k)).is_none())?;
        self.insert(Pane::View(k), Pane::view(beside), (LinearDir::Horizontal, 1, 0.5));
        Some(k)
    }

    /// Closes viewport `k`, but not the first.
    pub fn close(&mut self, k: usize) {
        if let Some(id) = self.tree.tiles.find_pane(&Pane::View(k)) {
            self.tree.remove_recursively(id);
        }
    }

    /// The viewports there are, by number.
    pub fn views(&self) -> impl Iterator<Item = usize> {
        (0..VIEWS).filter(|k| self.tree.tiles.find_pane(&Pane::view(*k)).is_some())
    }

    /// The plots on show.
    pub fn plots(&self) -> impl Iterator<Item = Plot> {
        self.tree.active_tiles().into_iter().filter_map(|id| match self.tree.tiles.get_pane(&id) {
            Some(Pane::Plot(plot)) => Some(*plot),
            _ => None,
        })
    }

    /// Opens a plot of `quantity` over the timeline, which stays on the spacecraft `of` if there is one.
    pub fn plot(&mut self, quantity: Quantity, of: Option<usize>) {
        let plot = Pane::Plot(Plot { quantity, of, follows: true });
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
            row.children.insert(place + after, new);
            if matches!(pane, Pane::View(_) | Pane::Map) {
                // Only of what the other had.
                let whole = row.shares[old];
                row.shares.set_share(old, whole * (1.0 - share));
                row.shares.set_share(new, whole * share);
                return;
            }
            // Of the whole row.
            let all: f32 = row.children.iter().map(|child| row.shares[*child]).sum::<f32>() - 1.0;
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
        self.dock.shown = self.dock.views().collect();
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
        // A plot or a viewport is gone; another panel keeps its place for when it is summoned.
        if let Some(id) = closed {
            if matches!(tree.tiles.get_pane(&id), Some(Pane::Plot(_) | Pane::View(_))) {
                tree.remove_recursively(id);
            } else {
                tree.set_visible(id, false);
            }
        }
        self.dock.tree = tree;
        if self.dock.views().all(|k| k != self.active) {
            self.active = 0;
        }
        asked
    }
}

impl Behavior<Pane> for Panels<'_> {
    fn pane_ui(&mut self, ui: &mut egui::Ui, id: TileId, pane: &mut Pane) -> UiResponse {
        ui.set_clip_rect(ui.max_rect().intersect(ui.clip_rect()));
        ui.visuals_mut().override_text_color = Some(TEXT);
        let scene = match *pane {
            Pane::Scene => Some(0),
            Pane::View(k) => Some(k),
            _ => None,
        };
        if let Some(k) = scene {
            space_frame(ui).inner_margin(0).show(ui, |ui| self.show.space(ui, k));
            return UiResponse::None;
        }
        let frame = egui::Frame::new().inner_margin(egui::Margin::symmetric(8, 4));
        frame.fill(ui.visuals().panel_fill).show(ui, |ui| {
            match pane {
                Pane::Objects => self.asked.extend(self.show.tree(ui)),
                Pane::Inspector => self.asked.extend(self.show.inspector(ui)),
                Pane::Timeline => self.show.timeline(ui),
                Pane::Plot(plot) => self.show.plot(ui, id, *plot),
                Pane::Map => self.show.map(ui),
                Pane::Margins => self.asked.extend(self.show.margins(ui)),
                Pane::Alerts => self.asked.extend(self.show.alerts(ui)),
                Pane::Scene | Pane::View(_) => {}
            }
            ui.take_available_space();
        });
        UiResponse::None
    }

    fn tab_title_for_pane(&mut self, pane: &Pane) -> WidgetText {
        match pane {
            Pane::Objects => "OBJECTS".into(),
            Pane::Scene => "SCENE".into(),
            Pane::View(k) => format!("SCENE {}", *k + 1).into(),
            Pane::Map => "GROUND MAP".into(),
            Pane::Margins => "MARGINS".into(),
            Pane::Alerts => "ALERTS".into(),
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
            Some(Pane::Scene) => self.asked.extend(self.show.view_bar(ui, 0)),
            Some(Pane::View(k)) => self.asked.extend(self.show.view_bar(ui, *k)),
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
        let mut dock = Dock::new(Quantity::Energy, false);
        dock.plot(Quantity::Range(1), None);
        dock.toggle(Pane::Objects);
        // A share that no decimal has.
        let root = dock.tree.root.expect("a root");
        let Some(Tile::Container(Container::Linear(rows))) = dock.tree.tiles.get_mut(root) else {
            panic!("rows")
        };
        rows.shares.set_share(rows.children[0], 1.0 / 3.0);
        assert!(dock.changed());
        dock.save(" mine ", vec![]).expect("saves");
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
        assert!(dock.save("Flight", vec![]).is_err() && dock.save(" ", vec![]).is_err());
    }

    #[test]
    fn a_workspace_without_a_scene_is_refused() {
        let layout = Tree::new_tabs(Id::unique("bare"), vec![Pane::Timeline]);
        let bare = [Workspace { name: "bare".into(), layout, views: vec![] }];
        let error = read(&serde_json::to_vec(&bare).expect("writes")).err();
        assert_eq!(error.as_deref(), Some("bare has no scene or no timeline"));
    }

    #[test]
    fn the_side_columns_go_by_the_width_unless_the_layout_was_changed() {
        let mut dock = Dock::new(Quantity::Speed, false);
        // At 1599 points the objects are behind the inspector.
        for (width, objects, inspector) in
            [(1599.0, false, true), (1199.0, false, false), (1600.0, true, true)]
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
