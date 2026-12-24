//! Trajectories as lines through the recorded states (ADR 0058 item 2, ADR 0059 item 3): one set of `f32` vertices
//! for the whole run, in pieces about `f64` anchors, and near the eye, where those would show their chords or their
//! rounding, vertices taken again from the curve about the eye.
//!
//! All tracks of a run have their vertices at the same epochs, so piece `k` is the same time of each.

use hifitime::Epoch;
use nalgebra::Vector3;

use crate::interpolate::Drawn;
use crate::recording::Recording;
use crate::view::{Eye, rebuild, to_render};

/// Vertices in a piece; its last is the next one's first.
pub const PIECE: usize = 129;
/// The greatest turn of the velocity between two vertices, rad.
const TURN: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// How far a chord may be seen off its curve, px.
pub const CHORD: f64 = 0.1;
/// A chord's greatest length in distances to the eye, which bounds the rounding of its ends.
const LONGEST: f64 = 8.0;

#[derive(Clone, Copy)]
struct Vertex {
    at: Epoch,
    position: Vector3<f64>,
    velocity: Vector3<f64>,
}

struct Piece {
    /// Of its first vertex.
    first: usize,
    /// Its middle vertex, m about the frame's centre.
    anchor: Vector3<f64>,
    /// Of its farthest vertex from the anchor, m.
    radius: f64,
    /// Along its chords, m.
    length: f64,
    /// The distance of the eye, m, that shows no chord and no rounding, at a focal length of one pixel and at any.
    smooth: [f64; 2],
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
    /// Whether it is before the cursor.
    pub past: bool,
    /// Its vertices, m from the eye, in the frame's axes.
    pub points: Vec<Vector3<f64>>,
}

/// How a frame draws the tracks.
pub struct Lines {
    /// By track, then piece: its anchor, m from the eye; `None` where `near` has it.
    pub anchors: Vec<Vec<Option<Vector3<f64>>>>,
    /// The piece the cursor is in: those before it are past.
    pub split: usize,
    /// The pieces near the eye and the cursor's.
    pub near: Vec<Strip>,
}

/// Every spacecraft's track, by id.
#[must_use]
pub fn tracks(run: &Recording) -> Vec<Track> {
    let at = |at: Epoch| -> Vec<Vertex> {
        let craft = run.at(at).into_iter();
        craft.map(|d| Vertex { at, position: d.position, velocity: d.velocity }).collect()
    };
    let mut epochs = run.epochs();
    let mut last = epochs.next().map_or(vec![], at);
    let mut tracks: Vec<_> = last.iter().map(|v| vec![*v]).collect();
    for epoch in epochs {
        let next = at(epoch);
        let turn = last.iter().zip(&next).map(|(a, b)| a.velocity.angle(&b.velocity));
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "0 to 360")]
        let parts = (turn.fold(0.0, f64::max) / TURN).ceil().max(1.0) as u32;
        let (from, step) = (last[0].at, (epoch - last[0].at) / f64::from(parts));
        for world in (1..parts).map(|j| at(from + step * f64::from(j))).chain([next.clone()]) {
            tracks.iter_mut().zip(world).for_each(|(track, v)| track.push(v));
        }
        last = next;
    }
    tracks.into_iter().map(Track::new).collect()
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
    fn new(vertices: Vec<Vertex>) -> Self {
        let pieces = (0..vertices.len() - 1).step_by(PIECE - 1).map(|first| {
            let part = &vertices[first..vertices.len().min(first + PIECE)];
            let anchor = part[part.len() / 2].position;
            let chords = || part.windows(2).map(|w| (w[1].position - w[0].position).norm());
            let length = chords().sum();
            let off = part.windows(2).map(|w| off(&w[0], &w[1])).fold(0.0, f64::max);
            let longest = chords().fold(0.0, f64::max);
            Piece {
                first,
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

    fn part(&self, piece: &Piece) -> &[Vertex] {
        &self.vertices[piece.first..self.vertices.len().min(piece.first + PIECE)]
    }

    /// [`PIECE`] vertices for each piece about its anchor, the last one repeated in a short piece.
    pub fn vertices(&self) -> impl Iterator<Item = [f32; 3]> {
        self.pieces.iter().flat_map(|piece| {
            let part = self.part(piece);
            (0..PIECE)
                .map(move |i| to_render(&(part[i.min(part.len() - 1)].position - piece.anchor)))
        })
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

/// Appends the curve after `a` up to `b` to `points`, halving chords until none shows.
fn refine(
    run: &Recording,
    (craft, eye): (usize, &Eye),
    [a, b]: [&Vertex; 2],
    halvings: u32,
    points: &mut Vec<Vector3<f64>>,
) {
    if halvings > 0 && coarse(a, b, eye) {
        let at = a.at + (b.at - a.at) * 0.5;
        let drawn = &run.at(at)[craft];
        let middle = Vertex { at, position: drawn.position, velocity: drawn.velocity };
        refine(run, (craft, eye), [a, &middle], halvings - 1, points);
        refine(run, (craft, eye), [&middle, b], halvings - 1, points);
    } else {
        points.push(b.position - eye.position);
    }
}

/// The lines of `tracks`, those of `run`, from `eye`, split at `cursor`, an epoch of the run.
#[must_use]
pub fn lines(run: &Recording, tracks: &[Track], eye: &Eye, cursor: Epoch) -> Lines {
    let now = run.at(cursor);
    let starts = |p: &Piece| tracks[0].vertices[p.first].at <= cursor;
    let split = tracks[0].pieces.partition_point(starts).saturating_sub(1);
    let mut near = vec![];
    let mut strip = |craft, past, vertices: &[Vertex]| {
        let Some(first) = vertices.first() else { return };
        let mut points = vec![first.position - eye.position];
        for w in vertices.windows(2) {
            // From 10 s, 30 halvings end at the clock's nanosecond: only an eye on the line itself needs them.
            refine(run, (craft, eye), [&w[0], &w[1]], 30, &mut points);
        }
        near.push(Strip { craft, past, points });
    };
    let anchors = tracks.iter().enumerate().map(|(craft, track)| {
        let offsets = track.pieces.iter().enumerate().map(|(k, piece)| {
            let part = track.part(piece);
            if k == split {
                let Drawn { position, velocity, .. } = now[craft];
                let middle = Vertex { at: cursor, position, velocity };
                // A vertex at the cursor is the middle itself.
                let before = &part[..part.partition_point(|v| v.at < cursor)];
                let after = &part[part.partition_point(|v| v.at <= cursor)..];
                strip(craft, true, &[before, &[middle]].concat());
                strip(craft, false, &[&[middle], after].concat());
            } else if track.near(piece, eye) {
                strip(craft, k < split, part);
            } else {
                return Some(piece.anchor - eye.position);
            }
            None
        });
        offsets.collect()
    });
    let anchors = anchors.collect();
    Lines { anchors, split, near }
}
