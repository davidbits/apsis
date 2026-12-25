//! A live session behind the interface: a thread of its own polls it, and another makes ready what frames draw, so that a
//! frame never waits for the session, and takes no longer when there is more to show.
use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use eframe::wgpu;

use super::map::{self, Tracks};
use super::palette::{Search, names};
use super::plot;
use super::render::Scene;
use crate::frame::Frame;
use crate::objects::Objects;
use crate::palette::Names;
use crate::quantity::Quantity;
use crate::recording::Recording;
use crate::source::{Live, Shown};
use crate::timeline::Row;

/// Between two looks at a session that has nothing new.
const REST: Duration = Duration::from_millis(5);

/// What of a run is on show.
#[derive(Clone, Default)]
pub(super) struct Wanted {
    pub frames: Vec<Frame>,
    pub curves: Vec<(usize, Quantity)>,
    pub map: bool,
    /// What the open palette looks for.
    pub search: Option<Search>,
}

/// A run with all that is made from it for the frames.
pub(super) struct Model {
    pub run: Arc<Recording>,
    pub rows: Vec<Row>,
    pub found_by: Names,
    /// What was looked for, and the places it has in `found_by`.
    pub found: Option<(Search, Vec<usize>)>,
    pub seen: HashMap<Frame, Arc<Scene>>,
    pub curves: HashMap<(usize, Quantity), plot::Drawn>,
    pub tracks: Tracks,
}

impl Model {
    pub fn new(run: Recording, wanted: &Wanted) -> Self {
        let frames: Vec<_> = Frame::offered(&run).collect();
        let found_by = names(&run, &frames, &Objects::new(&run));
        let find = |search: &Search| (search.clone(), search.find(&run, &frames, &found_by));
        let found = wanted.search.as_ref().map(find);
        let seen = |frame: &Frame| (*frame, Arc::new(Scene::new(&run, *frame)));
        let seen: HashMap<_, _> = wanted.frames.iter().map(seen).collect();
        let curves = wanted.curves.iter().map(|key| (*key, plot::Drawn::ready(&run, *key)));
        let fixed = seen.get(&Frame::Fixed).filter(|_| wanted.map);
        let tracks = fixed.map_or(vec![], |scene| map::tracks(&run, &scene.seen));
        let rows = Row::of(&run.events, run.span().0);
        Self { rows, found_by, found, curves: curves.collect(), tracks, seen, run: Arc::new(run) }
    }
}

/// Where the frames and the thread meet.
#[derive(Default)]
struct Desk {
    wanted: Wanted,
    /// What the frames are drawn on, once there is one.
    device: Option<wgpu::Device>,
    /// What the session shows since the last model was begun.
    shown: Option<Shown>,
    next: Option<Model>,
    /// For the thread that makes them to drop, as that takes time too.
    old: Vec<Model>,
    /// Whether the interface has left.
    left: bool,
}

/// The threads that follow a session.
pub(super) struct Follower {
    desk: Arc<Mutex<Desk>>,
    /// The one that has the session.
    thread: Option<JoinHandle<()>>,
}

fn lock(desk: &Mutex<Desk>) -> MutexGuard<'_, Desk> {
    desk.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Follower {
    /// Follows `live`, whose name in the interface is `name`; `wanted` is for what is ready before the first frame.
    pub fn new(name: String, live: Live, wanted: Wanted) -> Self {
        let (scene, first) = (live.scene().clone(), Recording::live(name, &live));
        let shown = Some(live.shown.clone());
        let desk = Arc::new(Mutex::new(Desk { wanted, shown, ..Desk::default() }));
        let [own, makers] = [(); 2].map(|()| Arc::clone(&desk));
        // Not waited for when the interface leaves: it has nothing to finish.
        thread::spawn(move || make(|shown| first.next(&scene, shown), &makers));
        Self { desk, thread: Some(thread::spawn(move || follow(live, &own))) }
    }

    /// Takes what is ready, and says what is wanted from now on.
    pub fn next(&self, wanted: Wanted) -> Option<Model> {
        let mut desk = lock(&self.desk);
        desk.wanted = wanted;
        desk.next.take()
    }

    /// Has what the frames draw put on `device` before they do.
    pub fn draw_on(&self, device: wgpu::Device) {
        lock(&self.desk).device = Some(device);
    }

    pub fn retire(&self, old: Model) {
        lock(&self.desk).old.push(old);
    }
}

impl Drop for Follower {
    /// Ends the session too, whose record is whole then; its prediction is cancelled, not waited for.
    fn drop(&mut self) {
        lock(&self.desk).left = true;
        // A panic of it was told of in the interface, as the run stands still.
        let _panicked = self.thread.take().map(JoinHandle::join);
    }
}

/// Polls `live` until the interface has left, and ends it.
fn follow(mut live: Live, desk: &Mutex<Desk>) {
    // Also while a model is made: a plan that is not seen before the next is lost.
    loop {
        let shown = live.poll().then(|| live.shown.clone());
        let mut desk = lock(desk);
        if desk.left {
            break;
        }
        desk.shown = shown.or(desk.shown.take());
        drop(desk);
        thread::sleep(REST);
    }
    // Its error, if any, came after the interface.
    if let Err(why) = live.close() {
        eprintln!("apsis-viewer: the session's record: {why}");
    }
}

/// Makes a model of what is shown last, whenever the one before is taken, until the interface has left.
fn make(run: impl Fn(&Shown) -> Recording, desk: &Mutex<Desk>) {
    loop {
        let mut now = lock(desk);
        if now.left {
            return;
        }
        let old = std::mem::take(&mut now.old);
        let shown = if now.next.is_none() { now.shown.take() } else { None };
        let (wanted, device) = (now.wanted.clone(), now.device.clone());
        drop(now);
        drop(old);
        let Some(shown) = shown else {
            thread::sleep(REST);
            continue;
        };
        let model = Model::new(run(&shown), &wanted);
        if let Some(device) = device.filter(|_| !lock(desk).left) {
            model.seen.values().for_each(|scene| _ = scene.vertices(&device));
        }
        lock(desk).next = Some(model);
    }
}
