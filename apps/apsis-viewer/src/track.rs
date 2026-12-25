//! Trajectories as lines through the recorded states (ADR 0058 item 2, ADR 0059 item 3): one set of `f32` vertices
//! for the whole run, in pieces about `f64` anchors, and near the eye, where those would show their chords or their
//! rounding, vertices taken again from the curve about the eye.
//!
//! All tracks of a run have their vertices at the same epochs, so piece `k` is the same time of each.

use std::collections::HashMap;
use std::f64::consts::TAU;
use std::ops::Range;

use hifitime::Epoch;
use nalgebra::Vector3;

use crate::crowd::Crowd;
use crate::frame::Frame;
use crate::interpolate::Drawn;
use crate::overlay::umbras;
use crate::recording::Recording;
use crate::source::State;
use crate::view::{Eye, rebuild, to_render};

/// Vertices in a piece; its last is the next one's first.
pub const PIECE: usize = 129;
/// The greatest turn of the velocity between two vertices, rad.
const TURN: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// How far a chord may be seen off its curve, px.
pub const CHORD: f64 = 0.1;
/// A chord's greatest length in distances to the eye, which bounds the rounding of its ends.
const LONGEST: f64 = 8.0;
/// From 10 s these end at the clock's nanosecond: only an eye on the line itself needs them all.
const HALVINGS: u32 = 30;

#[derive(Clone, Copy)]
struct Vertex {
    at: Epoch,
    position: Vector3<f64>,
    velocity: Vector3<f64>,
    /// How far the velocity in the run's frame has turned since the run's start, rad: a revolution is 2 pi of it on
    /// any orbit, and in any frame.
    turned: f64,
}

struct Piece {
    /// Of its first vertex, and of the one after its last.
    first: usize,
    end: usize,
    /// What its line is of.
    state: State,
    /// Its middle vertex, m about the frame's centre.
    anchor: Vector3<f64>,
    /// Of its farthest vertex from the anchor, m.
    radius: f64,
    /// Along its chords, m.
    length: f64,
    /// The distance of the eye, m, that shows no chord and no rounding, at a focal length of one pixel and at any.
    smooth: [f64; 2],
}

/// A run in one frame: what the viewports in it draw.
pub struct Seen {
    /// The frame.
    pub frame: Frame,
    /// Every spacecraft's track, by id.
    pub tracks: Vec<Track>,
    /// Where each of the run's marks is, m.
    pub marks: Vec<Vector3<f64>>,
    /// Every spacecraft's marks among those, by id.
    pub crowds: Vec<Crowd>,
    /// Every spacecraft, by id, where a stretch in umbra begins or ends: they are many, and the run takes too long for
    /// all of them in each picture.
    edges: HashMap<(usize, Epoch), Drawn>,
}

impl Seen {
    /// `run` in `frame`.
    #[must_use]
    pub fn new(run: &Recording, frame: Frame) -> Self {
        let place = |mark: &crate::events::Mark| match frame {
            Frame::Inertial => mark.place,
            // Only RTN axes need the spacecraft.
            Frame::Fixed => frame.axes(run, mark.at, &[]).point(&mark.place),
            Frame::Rtn(_) => frame.axes(run, mark.at, &run.at(mark.at)).point(&mark.place),
        };
        let marks: Vec<_> = run.events.marks.iter().map(place).collect();
        let mut own = vec![vec![]; run.names.len()];
        for (k, mark) in run.events.marks.iter().enumerate() {
            own[run.events.all[mark.event].craft].push(k);
        }
        let crowds = own.into_iter().map(|own| Crowd::new(own, &marks)).collect();
        let (start, end) = run.span();
        let ends = |id| umbras(run, id, [start, end]).into_iter().flatten().map(move |at| (id, at));
        let edges = (0..run.names.len()).flat_map(ends);
        let edges = edges.map(|(id, at)| ((id, at), frame.drawn(run, at).swap_remove(id)));
        Self { frame, tracks: tracks(run, frame), marks, crowds, edges: edges.collect() }
    }
}

/// One spacecraft's trajectory.
pub struct Track {
    vertices: Vec<Vertex>,
    pieces: Vec<Piece>,
}

/// A line of one spacecraft near the eye.
pub struct Strip {
    /// The spacecraft's id.
    pub craft: usize,
    /// What it is of.
    pub state: State,
    /// Whether it is before the cursor.
    pub past: bool,
    /// Its vertices, m from the eye, in the frame's axes.
    pub points: Vec<Vector3<f64>>,
    /// Of each, how far the velocity turns from the cursor to it, rad; negative before the cursor.
    pub turns: Vec<f64>,
}

/// The dashes of a line, of one length on the screen whatever the zoom, which stay in place while the cursor moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dash {
    /// What the line is of, by which it is dashed.
    pub state: State,
    /// From one to the next, rad of the velocity's turn; 0 where the line has no length.
    pub period: f64,
    /// How far into a dash the first vertex is, in periods.
    pub phase: f64,
}

/// From one dash to the next on the screen, px, to a factor of the root of two.
const DASH: f64 = 16.0;

impl Dash {
    /// Of a line of `state` that is `length` m long over a turn from `from` to `to`, rad, and `distance` m from `eye`.
    #[must_use]
    pub fn new(state: State, length: f64, [from, to]: [f64; 2], distance: f64, eye: &Eye) -> Self {
        let turn = DASH * distance / eye.focal() * (to - from) / length;
        // By powers of two, so that dashes only halve or join while the eye moves; of a whole turn, so that those of one
        // revolution lie on those of the next and leave their gaps open.
        let whole = if turn.is_normal() { (turn / TAU).log2().round().exp2() * TAU } else { 0.0 };
        let period = whole.min(TAU);
        let phase = if period > 0.0 { (from / period).rem_euclid(1.0) } else { 0.0 };
        Self { state, period, phase }
    }
}

/// How a frame draws the tracks.
pub struct Lines {
    /// By track, then piece: its anchor, m from the eye; `None` where `near` has it.
    pub anchors: Vec<Vec<Option<Vector3<f64>>>>,
    /// By track, then piece: from the cursor to its first vertex, rad, as [`Strip::turns`].
    pub turns: Vec<Vec<f64>>,
    /// By track, then piece: how it is dashed.
    pub dashes: Vec<Vec<Dash>>,
    /// Of each track, how far the velocity has turned at the cursor, rad.
    pub turned: Vec<f64>,
    /// The piece the cursor is in: those before it are past.
    pub split: usize,
    /// The pieces near the eye and the cursor's.
    pub near: Vec<Strip>,
}

/// Every spacecraft's track in `frame`, by id.
#[must_use]
pub fn tracks(run: &Recording, frame: Frame) -> Vec<Track> {
    // One line for each stretch of the run: nothing joins the states of two predictions.
    let ends: Vec<_> = run.spans.iter().map(|s| (s.state, s.ends)).collect();
    // The run's own world, and the frame then.
    let at = |at: Epoch| {
        let world = run.at(at);
        let axes = frame.axes(run, at, &world);
        (at, world, axes)
    };
    let start = at(run.span().0);
    let vertices = |(at, world, axes): &(Epoch, Vec<Drawn>, _)| -> Vec<Vertex> {
        let axes: &crate::frame::Axes = axes;
        let vertex =
            |d: Drawn| Vertex { at: *at, position: d.position, velocity: d.velocity, turned: 0.0 };
        axes.drawn(world).into_iter().map(vertex).collect()
    };
    let mut tracks: Vec<_> = vertices(&start).into_iter().map(|v| vec![v]).collect();
    let mut lines = vec![];
    // The vertex before, and the state before.
    let (mut before, mut last) = (start.clone(), start);
    let mut epochs = run.epochs().skip(1).peekable();
    for (state, (from, to)) in ends {
        let first = if from == last.0 {
            tracks[0].len() - 1
        } else {
            let next = at(from);
            for (id, mut v) in vertices(&next).into_iter().enumerate() {
                let turn = before.1[id].velocity.angle(&next.1[id].velocity);
                v.turned = tracks[id][tracks[id].len() - 1].turned + turn;
                tracks[id].push(v);
            }
            (before, last) = (next.clone(), next);
            tracks[0].len() - 1
        };
        let within = std::iter::from_fn(|| epochs.next_if(|at| *at <= to));
        let within: Vec<_> = within.filter(|at| *at > from).collect();
        let rest = (within.last().copied().unwrap_or(from) < to).then_some(to);
        for epoch in within.into_iter().chain(rest) {
            let next = at(epoch);
            let turns = last.1.iter().zip(&next.1).map(|(a, b)| a.velocity.angle(&b.velocity));
            let turn = turns.fold(last.2.turned(&next.2), f64::max);
            #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "0 to 360")]
            let parts = (turn / TURN).ceil().max(1.0) as u32;
            let (from, step) = (last.0, (epoch - last.0) / f64::from(parts));
            for world in (1..parts).map(|j| at(from + step * f64::from(j))).chain([next.clone()]) {
                for (id, mut v) in vertices(&world).into_iter().enumerate() {
                    let track = &mut tracks[id];
                    let turn = before.1[id].velocity.angle(&world.1[id].velocity);
                    v.turned = track[track.len() - 1].turned + turn;
                    track.push(v);
                }
                before = world;
            }
            last = next;
        }
        lines.push((state, first..tracks[0].len()));
    }
    tracks.into_iter().map(|vertices| Track::new(vertices, &lines)).collect()
}

/// How far the middle of the curve from `a` to `b` is from its chord's, m: a cubic Hermite's (v0 - v1) h / 8.
fn off(a: &Vertex, b: &Vertex) -> f64 {
    (b.velocity - a.velocity).norm() * (b.at - a.at).to_seconds() / 8.0
}

/// The point of the chord from `a` to `b` nearest to `eye`.
fn nearest(a: &Vertex, b: &Vertex, eye: &Eye) -> Vector3<f64> {
    let chord = b.position - a.position;
    let along = (eye.position - a.position).dot(&chord) / chord.norm_squared();
    a.position + chord * along.clamp(0.0, 1.0)
}

/// Whether the chord is seen off its curve from `eye`, or is too long for its distance.
fn coarse(a: &Vertex, b: &Vertex, eye: &Eye) -> bool {
    let distance = (nearest(a, b, eye) - eye.position).norm();
    off(a, b) * eye.focal() > CHORD * distance
        || (b.position - a.position).norm() > LONGEST * distance
}

impl Track {
    /// Through `vertices`, those of each of `lines` for themselves.
    fn new(vertices: Vec<Vertex>, lines: &[(State, Range<usize>)]) -> Self {
        let firsts = lines.iter().flat_map(|(state, line)| {
            let firsts = (line.start..line.end - 1).step_by(PIECE - 1);
            firsts.map(move |first| (*state, first, line.end.min(first + PIECE)))
        });
        let pieces = firsts.map(|(state, first, end)| {
            let part = &vertices[first..end];
            let anchor = part[part.len() / 2].position;
            let chords = || part.windows(2).map(|w| (w[1].position - w[0].position).norm());
            let length = chords().sum();
            let off = part.windows(2).map(|w| off(&w[0], &w[1])).fold(0.0, f64::max);
            let longest = chords().fold(0.0, f64::max);
            Piece {
                first,
                end,
                state,
                anchor,
                radius: part.iter().map(|v| (v.position - anchor).norm()).fold(0.0, f64::max),
                length,
                smooth: [off / CHORD, longest / LONGEST],
            }
        });
        Self { pieces: pieces.collect(), vertices }
    }

    /// Of its farthest vertex from the frame's centre, m.
    #[must_use]
    pub fn extent(&self) -> f64 {
        self.vertices.iter().map(|v| v.position.norm()).fold(0.0, f64::max)
    }

    /// The epoch and the place, m, of every vertex.
    pub fn places(&self) -> impl Iterator<Item = (Epoch, Vector3<f64>)> {
        self.vertices.iter().map(|v| (v.at, v.position))
    }

    fn part(&self, piece: &Piece) -> &[Vertex] {
        &self.vertices[piece.first..piece.end]
    }

    /// [`PIECE`] vertices for each piece, the last one repeated in a short piece: the place about its anchor, m, and
    /// the turn since its first vertex, rad.
    pub fn vertices(&self) -> impl Iterator<Item = [f32; 4]> {
        self.pieces.iter().flat_map(|piece| {
            let part = self.part(piece);
            (0..PIECE).map(move |i| {
                let vertex = &part[i.min(part.len() - 1)];
                point(&(vertex.position - piece.anchor), vertex.turned - part[0].turned)
            })
        })
    }

    /// How far the velocity has turned at `at`, rad; as good as the vertices, which are half a degree apart.
    fn turned(&self, at: Epoch) -> f64 {
        // A session's first plan has one state until a part is out.
        let last = self.vertices.len() - 1;
        let next = self.vertices.partition_point(|v| v.at <= at).min(last);
        if next == 0 {
            return self.vertices[0].turned;
        }
        let (a, b) = (&self.vertices[next - 1], &self.vertices[next]);
        a.turned + (b.turned - a.turned) * ((at - a.at).to_seconds() / (b.at - a.at).to_seconds())
    }

    /// The epochs a revolution before `at` and one after, or the run's ends.
    #[must_use]
    pub fn revolution(&self, at: Epoch) -> [Epoch; 2] {
        self.around(at, 1.0)
    }

    /// The epochs this many `revolutions` before `at` and after it, or the run's ends.
    #[must_use]
    pub fn around(&self, at: Epoch, revolutions: f64) -> [Epoch; 2] {
        let (turned, reach) = (self.turned(at), revolutions * TAU);
        let from = self.vertices.partition_point(|v| v.turned < turned - reach);
        let to = self.vertices.partition_point(|v| v.turned <= turned + reach);
        [self.vertices[from].at, self.vertices[to - 1].at]
    }

    /// Whether the vertices about the piece's anchor would not do from `eye`.
    fn near(&self, piece: &Piece, eye: &Eye) -> bool {
        let [chord, rounding] = piece.smooth;
        let smooth = (chord * eye.focal()).max(rounding).max(piece.length / 1000.0);
        // All of the piece first, as most are far away.
        (piece.anchor - eye.position).norm() - piece.radius <= smooth
            && self.part(piece).windows(2).any(|w| {
                coarse(&w[0], &w[1], eye)
                    || rebuild(&nearest(&w[0], &w[1], eye), piece.length, &eye.position)
            })
    }
}

/// A vertex for the renderer: `relative`, m, and `turn`, rad.
#[must_use]
pub fn point(relative: &Vector3<f64>, turn: f64) -> [f32; 4] {
    let [x, y, z] = to_render(relative);
    #[expect(clippy::cast_possible_truncation, reason = "the renderer takes f32")]
    let turn = turn as f32;
    [x, y, z, turn]
}

/// Appends the curve after `a` up to `b` to `strip`, `now` being the turn at the cursor, halving chords until none shows.
fn refine(
    (run, frame): (&Recording, Frame),
    (eye, now): (&Eye, f64),
    [a, b]: [&Vertex; 2],
    halvings: u32,
    strip: &mut Strip,
) {
    if halvings > 0 && coarse(a, b, eye) {
        let at = a.at + (b.at - a.at) * 0.5;
        let drawn = &frame.drawn(run, at)[strip.craft];
        let turned = f64::midpoint(a.turned, b.turned);
        let middle = Vertex { at, position: drawn.position, velocity: drawn.velocity, turned };
        refine((run, frame), (eye, now), [a, &middle], halvings - 1, strip);
        refine((run, frame), (eye, now), [&middle, b], halvings - 1, strip);
    } else {
        strip.points.push(b.position - eye.position);
        strip.turns.push(b.turned - now);
    }
}

/// The curve of spacecraft `craft` from one epoch of the run to a later one, m from `eye`.
#[must_use]
pub fn arc(
    run: &Recording,
    Seen { frame, tracks, edges, .. }: &Seen,
    eye: &Eye,
    craft: usize,
    [from, to]: [Epoch; 2],
) -> Vec<Vector3<f64>> {
    let track = &tracks[craft];
    let end = |at| {
        let known = edges.get(&(craft, at)).map(|d| (d.position, d.velocity));
        let (position, velocity) = known.unwrap_or_else(|| {
            let drawn = &frame.drawn(run, at)[craft];
            (drawn.position, drawn.velocity)
        });
        Vertex { at, position, velocity, turned: track.turned(at) }
    };
    let first = track.vertices.partition_point(|v| v.at <= from);
    let last = track.vertices.partition_point(|v| v.at < to).max(first);
    let vertices = [&[end(from)], &track.vertices[first..last], &[end(to)]].concat();
    let points = vec![vertices[0].position - eye.position];
    let state = run.span_at(from).state;
    let mut strip = Strip { craft, state, past: true, points, turns: vec![0.0] };
    for w in vertices.windows(2) {
        refine((run, *frame), (eye, 0.0), [&w[0], &w[1]], HALVINGS, &mut strip);
    }
    strip.points
}

/// The lines of `seen`, which is `run`, from `eye`, split at `cursor`, an epoch of the run.
#[must_use]
pub fn lines(run: &Recording, seen: &Seen, eye: &Eye, cursor: Epoch) -> Lines {
    let (frame, tracks) = (seen.frame, &seen.tracks);
    let now = frame.drawn(run, cursor);
    let starts = |p: &Piece| tracks[0].vertices[p.first].at <= cursor;
    let split = tracks[0].pieces.partition_point(starts).saturating_sub(1);
    let mut near = vec![];
    let turned: Vec<_> = tracks.iter().map(|t| t.turned(cursor)).collect();
    let mut strip = |craft: usize, (state, past), vertices: &[Vertex]| {
        let Some(first) = vertices.first() else { return };
        let turns = vec![first.turned - turned[craft]];
        let points = vec![first.position - eye.position];
        let mut strip = Strip { craft, state, past, points, turns };
        for w in vertices.windows(2) {
            refine((run, frame), (eye, turned[craft]), [&w[0], &w[1]], HALVINGS, &mut strip);
        }
        near.push(strip);
    };
    let anchors = tracks.iter().enumerate().map(|(craft, track)| {
        let offsets = track.pieces.iter().enumerate().map(|(k, piece)| {
            let part = track.part(piece);
            if k == split {
                let Drawn { position, velocity, .. } = now[craft];
                let turned = turned[craft];
                let middle = Vertex { at: cursor, position, velocity, turned };
                // A vertex at the cursor is the middle itself.
                let before = &part[..part.partition_point(|v| v.at < cursor)];
                let after = &part[part.partition_point(|v| v.at <= cursor)..];
                strip(craft, (piece.state, true), &[before, &[middle]].concat());
                strip(craft, (piece.state, false), &[&[middle], after].concat());
            } else if track.near(piece, eye) {
                strip(craft, (piece.state, k < split), part);
            } else {
                return Some(piece.anchor - eye.position);
            }
            None
        });
        offsets.collect()
    });
    let anchors = anchors.collect();
    let turns = tracks.iter().zip(&turned).map(|(track, now)| {
        track.pieces.iter().map(|piece| track.vertices[piece.first].turned - now).collect()
    });
    let turns = turns.collect();
    let dashes = tracks.iter().map(|track| {
        let dash = |piece: &Piece| {
            let part = track.part(piece);
            let turned = [part[0].turned, part[part.len() - 1].turned];
            let distance = (piece.anchor - eye.position).norm();
            Dash::new(piece.state, piece.length, turned, distance, eye)
        };
        track.pieces.iter().map(dash).collect()
    });
    Lines { anchors, turns, dashes: dashes.collect(), turned, split, near }
}
