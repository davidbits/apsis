//! The ground map: places on the central body by the engine's geodetic conversion, on an equirectangular chart (ADR 0059
//! item 8). Longitudes and latitudes are geodetic on WGS 84, rad; positions are m from the centre in ITRF93 axes.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use apsis_core::access::Station;
use apsis_core::frame::{Geodetic, geodetic};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;

use crate::track::Track;

/// Revolutions of a ground track that are drawn on each side of the cursor at most: a day in LEO is a mesh.
pub const REVOLUTIONS: f64 = 2.0;
/// Those on each side of the cursor that are bright.
const BRIGHT: f64 = 0.5;

/// The longest step in longitude between two points of a line, but for one through a pole, rad.
const STEP: f64 = 5.0 * PI / 180.0;
/// Of the azimuths a footprint is made of, rad.
const AZIMUTH: f64 = 2.0 * PI / 180.0;
/// From half a degree these end within a decimetre of the pole.
const HALVINGS: u32 = 20;

/// A point of a line on the chart.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spot {
    /// What the line runs along, such as seconds from the run's start.
    pub at: f64,
    /// Longitude in [-pi, pi] and latitude.
    pub place: [f64; 2],
}

fn spot((at, position): (f64, Vector3<f64>)) -> Spot {
    let Geodetic { longitude, latitude, .. } = geodetic(&position);
    Spot { at, place: [longitude, latitude] }
}

/// The line under `points`, in parts: one ends at an edge of the chart, at the antimeridian or a pole, where the next
/// comes in at the other side.
#[must_use]
pub fn unrolled(points: impl IntoIterator<Item = (f64, Vector3<f64>)>) -> Vec<Vec<Spot>> {
    let mut points = points.into_iter();
    let Some(mut last) = points.next() else { return vec![] };
    let mut parts = vec![vec![spot(last)]];
    for next in points {
        join([last, next], HALVINGS, &mut parts);
        last = next;
    }
    parts
}

/// Goes on from the last of `parts`, which is at `a`, to `b`.
fn join([a, b]: [(f64, Vector3<f64>); 2], halvings: u32, parts: &mut Vec<Vec<Spot>>) {
    let (p, q) = (spot(a), spot(b));
    // The shorter way round.
    let turn = (q.place[0] - p.place[0] + PI).rem_euclid(TAU) - PI;
    if turn.abs() > STEP && halvings > 0 {
        let middle = (f64::midpoint(a.0, b.0), (a.1 + b.1) / 2.0);
        join([a, middle], halvings - 1, parts);
        join([middle, b], halvings - 1, parts);
        return;
    }
    let edges = if turn.abs() > STEP {
        let pole = FRAC_PI_2.copysign(p.place[1]);
        Some([[p.place[0], pole], [q.place[0], pole]])
    } else if (q.place[0] - p.place[0]).abs() > PI {
        let edge = PI.copysign(p.place[0]);
        let share = (edge - p.place[0]) / turn;
        let latitude = p.place[1] + (q.place[1] - p.place[1]) * share;
        Some([[edge, latitude], [-edge, latitude]])
    } else {
        None
    };
    if let Some([out, back]) = edges {
        let at = f64::midpoint(p.at, q.at);
        parts.last_mut().expect("begun").push(Spot { at, place: out });
        parts.push(vec![Spot { at, place: back }]);
    }
    parts.last_mut().expect("begun").push(q);
}

/// What is drawn of a ground track, seconds from the run's start.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stretch {
    /// From when to when.
    pub drawn: [f64; 2],
    /// The part of that about the cursor, if any: from, the cursor or the end nearest to it, to.
    pub bright: Option<[f64; 3]>,
    /// Whether the window has more than is drawn.
    pub capped: bool,
}

impl Stretch {
    /// Of `track` in a `window` of a run from `start`, about `cursor` or the window's end nearest to it.
    #[must_use]
    pub fn new(track: &Track, start: Epoch, [from, to]: [f64; 2], cursor: Epoch) -> Self {
        let around = |at: Epoch, revolutions: f64| {
            track.around(at, revolutions).map(|at| (at - start).to_seconds())
        };
        let now = (cursor - start).to_seconds();
        let inside = now >= from && now <= to;
        let middle = if inside { cursor } else { start + now.clamp(from, to) * Unit::Second };
        let [first, last] = around(middle, REVOLUTIONS);
        let drawn = [first.max(from), last.min(to)];
        let [first, last] = around(cursor, BRIGHT);
        let (first, last) = (first.max(drawn[0]), last.min(drawn[1]));
        let bright = (first < last).then(|| [first, now.clamp(first, last), last]);
        // To the millisecond that times are shown to.
        let capped = drawn[0] > from + 1e-3 || drawn[1] < to - 1e-3;
        Self { drawn, bright, capped }
    }

    /// What is drawn of its track's line `parts`: all of it, then over it what is bright after the cursor, and before.
    #[must_use]
    pub fn layers(&self, parts: &[Vec<Spot>]) -> [Vec<Vec<Spot>>; 3] {
        let after = self.bright.map(|[_, now, to]| [now, to]);
        let before = self.bright.map(|[from, now, _]| [from, now]);
        [Some(self.drawn), after, before].map(|span| span.map_or(vec![], |span| clip(parts, span)))
    }
}

/// The point of `part` at `at`, which is within it, on the line between two of its points.
fn along(part: &[Spot], at: f64) -> Spot {
    let next = part.partition_point(|s| s.at <= at).clamp(1, part.len() - 1);
    let (a, b) = (&part[next - 1], &part[next]);
    let share = if b.at > a.at { (at - a.at) / (b.at - a.at) } else { 0.0 };
    Spot { at, place: [0, 1].map(|i| a.place[i] + (b.place[i] - a.place[i]) * share) }
}

/// What of the line `parts` runs from `from` to `to`.
#[must_use]
pub fn clip(parts: &[Vec<Spot>], [from, to]: [f64; 2]) -> Vec<Vec<Spot>> {
    let cut = |part: &Vec<Spot>| {
        let (from, to) = (part.first()?.at.max(from), part.last()?.at.min(to));
        if from >= to {
            return None;
        }
        let first = part.partition_point(|s| s.at <= from);
        let last = part.partition_point(|s| s.at < to).max(first);
        Some([&[along(part, from)], &part[first..last], &[along(part, to)]].concat())
    };
    parts.iter().filter_map(cut).collect()
}

/// Where a spacecraft `height` m over the ellipsoid is just at the mask of `station`, all around it by azimuth, rad:
/// it is seen inside. Empty for a height that is not over the station's.
#[must_use]
pub fn footprint(station: &Station, height: f64) -> Vec<(f64, Vector3<f64>)> {
    let Geodetic { latitude, longitude, height: own } = station.location;
    if height.partial_cmp(&own) != Some(std::cmp::Ordering::Greater) {
        return vec![];
    }
    let (from, up) = (station.location.itrf93(), normal(longitude, latitude));
    let east = Vector3::new(-longitude.sin(), longitude.cos(), 0.0);
    let north = up.cross(&east);
    let mut azimuths: Vec<_> = station.mask.iter().map(|m| m.0).collect();
    azimuths.extend((0..180).map(|k| f64::from(k) * AZIMUTH));
    azimuths.sort_by(f64::total_cmp);
    let mut points: Vec<_> = azimuths
        .into_iter()
        .map(|azimuth| {
            let (sin, cos) = station.min_elevation(azimuth).sin_cos();
            let level = north * azimuth.cos() + east * azimuth.sin();
            let ray = level * cos + up * sin;
            // On a sphere through the station first, then by Newton's method on the engine's height.
            let r = from.norm();
            let along = from.dot(&ray);
            let mut reach = (along * along + (r + height - own).powi(2) - r * r).sqrt() - along;
            for _ in 0..3 {
                let there = geodetic(&(from + ray * reach));
                let climb = normal(there.longitude, there.latitude).dot(&ray);
                reach += (height - there.height) / climb;
            }
            (azimuth, from + ray * reach)
        })
        .collect();
    // Closed.
    points.extend(points.first().map(|p| (TAU, p.1)));
    points
}

/// The ellipsoid's outward unit normal.
#[must_use]
pub fn normal(longitude: f64, latitude: f64) -> Vector3<f64> {
    let (sin, cos) = latitude.sin_cos();
    Vector3::new(cos * longitude.cos(), cos * longitude.sin(), sin)
}

/// The latitude at `longitude` where the Sun, towards the unit vector `sun`, is on the horizon: the day is on the side
/// of the pole that has it.
#[must_use]
pub fn terminator(sun: &Vector3<f64>, longitude: f64) -> f64 {
    let level = sun.x * longitude.cos() + sun.y * longitude.sin();
    (-level / sun.z).atan()
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    /// A circular pass 7000 km from the centre, `tilt` rad from the axis at its nearest, half a degree a step.
    fn pass(tilt: f64) -> Vec<(f64, Vector3<f64>)> {
        let across = Vector3::new(tilt.sin(), 0.0, tilt.cos());
        let point = |k: i32| {
            let angle = f64::from(k).to_radians() / 2.0 + 0.001;
            (f64::from(k), (across * angle.cos() + Vector3::y() * angle.sin()) * 7e6)
        };
        (-100..=100).map(point).collect()
    }

    fn assert_no_jump(parts: &[Vec<Spot>]) {
        for pair in parts.iter().flat_map(|part| part.windows(2)) {
            let step = (pair[1].place[0] - pair[0].place[0]).abs();
            assert!(step <= STEP + 1e-12, "{pair:?}");
        }
    }

    #[test]
    fn a_line_over_the_antimeridian_ends_at_one_edge_and_begins_at_the_other() {
        let at = |lon: f64, lat: f64| normal(lon.to_radians(), lat.to_radians()) * 7e6;
        for sign in [1.0, -1.0] {
            let parts = unrolled([(0.0, at(sign * 179.0, 10.0)), (2.0, at(sign * -179.0, 12.0))]);
            let [out, back] = &parts[..] else { panic!("{parts:?}") };
            let ends = [out[1].place, back[0].place];
            assert_eq!([ends[0][0], ends[1][0]], [PI * sign, -PI * sign]);
            assert_eq!(ends[0][1], ends[1][1]);
            assert_abs_diff_eq!(ends[0][1].to_degrees(), 11.0, epsilon = 0.2);
            assert_no_jump(&parts);
        }
    }

    #[test]
    fn a_pass_over_a_pole_is_drawn_up_to_it_and_down_the_other_side() {
        for tilt in [0.0, 1e-9, 1e-3, 0.02] {
            for south in [false, true] {
                let turn = |(at, p): (f64, Vector3<f64>)| (at, if south { -p } else { p });
                let parts = unrolled(pass(tilt).into_iter().map(turn));
                assert_no_jump(&parts);
                let spots: Vec<_> = parts.iter().flatten().collect();
                let highest = spots.iter().map(|s| s.place[1].abs()).fold(0.0, f64::max);
                // Geodetic latitude is up to 1.3e-4 over the geocentric one there.
                assert_abs_diff_eq!(highest, FRAC_PI_2 - tilt, epsilon = 1.4e-4);
                // It comes from one side and leaves at the other, from within 50 degrees of the pole.
                let [first, last] = [spots[0], spots[spots.len() - 1]].map(|s| s.place);
                assert_abs_diff_eq!((first[0] - last[0]).abs(), PI, epsilon = 0.06);
                assert!(first[1].abs() < 0.75 && last[1].abs() < 0.75);
                // Every part goes on where the one before it left.
                for pair in parts.windows(2) {
                    let (out, back) = (pair[0][pair[0].len() - 1].place, pair[1][0].place);
                    assert_eq!(out[1], back[1]);
                    let near = |a: f64, b: f64| (a - b).abs() < 1e-15;
                    let edges = near(out[0].abs(), PI) && near(out[0], -back[0]);
                    assert!(near(out[1].abs(), FRAC_PI_2) || edges);
                }
            }
        }
    }

    #[test]
    fn a_line_is_cut_between_its_points_and_only_where_it_runs() {
        let spot = |at: f64, x: f64| Spot { at, place: [x, -x] };
        let parts = [vec![spot(0.0, 1.0), spot(2.0, 2.0)], vec![spot(2.0, -2.0), spot(6.0, 0.0)]];
        let cut = clip(&parts, [1.0, 5.0]);
        assert_eq!(cut, [[spot(1.0, 1.5), spot(2.0, 2.0)], [spot(2.0, -2.0), spot(5.0, -0.5)]]);
        // Between two points, and nowhere.
        assert_eq!(clip(&parts, [3.0, 4.0]), [[spot(3.0, -1.5), spot(4.0, -1.0)]]);
        assert_eq!(clip(&parts, [0.0, 6.0]), parts);
        assert!(clip(&parts, [4.0, 3.0]).is_empty() && clip(&parts, [7.0, 9.0]).is_empty());
    }

    #[test]
    fn a_footprint_is_where_the_mask_is_and_its_height_the_crafts() {
        let location = Geodetic { latitude: 1.2, longitude: 3.0, height: 300.0 };
        let mask = vec![(0.0, 0.1), (2.0, 0.3), (4.0, -0.01)];
        let station = Station { location, mask, availability: None };
        for height in [5e5, 3.6e7] {
            let points = footprint(&station, height);
            assert_eq!(points[0].1, points[points.len() - 1].1);
            for (azimuth, p) in &points[..points.len() - 1] {
                assert_abs_diff_eq!(geodetic(p).height, height, epsilon = 1e-3);
                let rho = (p - location.itrf93()).normalize();
                let elevation = rho.dot(&normal(3.0, 1.2)).asin();
                assert_abs_diff_eq!(elevation, station.min_elevation(*azimuth), epsilon = 1e-9);
            }
        }
        assert!(footprint(&station, 100.0).is_empty() && footprint(&station, f64::NAN).is_empty());
    }

    #[test]
    fn the_sun_is_on_the_horizon_along_the_day_and_night_line() {
        for declination in [23.4_f64, 0.01, -10.0] {
            let sun = normal(0.4, declination.to_radians());
            for k in -18..=18 {
                let longitude = f64::from(k) * PI / 18.0;
                let latitude = terminator(&sun, longitude);
                assert_abs_diff_eq!(normal(longitude, latitude).dot(&sun), 0.0, epsilon = 1e-12);
            }
        }
    }
}
