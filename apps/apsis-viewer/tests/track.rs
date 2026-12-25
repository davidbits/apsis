//! The lines drawn for a run, against the engine's own states in `f64`.

mod common;

use apsis_viewer::camera::{Camera, Focus};
use apsis_viewer::frame::Frame;
use apsis_viewer::ground::{Stretch, unrolled};
use apsis_viewer::source::State;
use apsis_viewer::track::{self, CHORD, Dash, PIECE, Seen};
use apsis_viewer::view::{Eye, to_render};
use common::recording;
use hifitime::Unit;
use nalgebra::{Matrix4, Vector3, Vector4};
use std::f64::consts::TAU;

const SIZE: [f64; 2] = [1920.0, 1080.0];

/// The pixel the renderer's `f32` path gives a point `relative` m from the eye.
fn drawn(eye: &Eye, relative: &Vector3<f64>) -> [f64; 2] {
    let [x, y, z] = to_render(relative);
    let clip = Matrix4::from(eye.matrix()) * Vector4::new(x, y, z, 1.0);
    let [x, y] = [clip.x / clip.w, clip.y / clip.w].map(f64::from);
    [f64::midpoint(x, 1.0) * SIZE[0], (1.0 - y) / 2.0 * SIZE[1]]
}

fn apart(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// The point of the chord nearest to `p`, its ends rounded as the renderer has them; all m from the eye.
fn on_chord(p: &Vector3<f64>, ends: &[Vector3<f64>]) -> Vector3<f64> {
    let [a, b] = [0, 1].map(|i| Vector3::from(to_render(&ends[i])).cast::<f64>());
    let chord = b - a;
    a + chord * ((p - a).dot(&chord) / chord.norm_squared()).clamp(0.0, 1.0)
}

#[test]
fn near_the_craft_the_line_is_the_curve_without_jitter() {
    let run = recording("track_smooth");
    let seen = Seen::new(&run, Frame::Inertial);
    let direction = Vector3::new(0.3, -0.5, 0.8);
    for seconds in [3000.0, 3007.3, 21_600.0, 70_123.4] {
        let cursor = run.span().0 + seconds * Unit::Second;
        let craft = run.at(cursor)[0].position;
        for distance in [5.0, 300.0, 2e4, 4e5] {
            let camera = Camera::towards(Focus::Craft(0), &direction, distance);
            let eye = camera.eye(&craft, (&Vector3::zeros(), 6.4e6), SIZE);
            let lines = track::lines(&run, &seen, &eye, cursor);
            let strips: Vec<_> = lines.near.iter().map(|s| &s.points).collect();
            for point in strips.iter().flat_map(|s| s.iter()) {
                let Some(exact) = eye.project(&(eye.position + point)) else { continue };
                if exact[0].abs() < 1e4 && exact[1].abs() < 1e4 {
                    let error = apart(drawn(&eye, point), exact);
                    assert!(error < 0.01, "{seconds} s, {distance} m: {error} px");
                }
            }
            // The curve itself, to either side of the craft, by the drawn chords.
            let ahead = (-40..=40).map(|k| f64::from(k) * distance / 40.0 / 7600.0);
            for dt in ahead {
                let truth = run.at(cursor + dt * Unit::Second)[0].position;
                let pixel = eye.project(&truth).expect("in front");
                let relative = truth - eye.position;
                let off = strips
                    .iter()
                    .flat_map(|s| s.windows(2))
                    .filter_map(|w| eye.project(&(eye.position + on_chord(&relative, w))))
                    .map(|drawn| apart(pixel, drawn))
                    .fold(f64::INFINITY, f64::min);
                assert!(off < CHORD, "{seconds} s, {distance} m, {dt} s: {off} px");
            }
        }
    }
}

#[test]
fn far_away_only_the_cursors_piece_is_rebuilt_and_it_is_split_at_the_craft() {
    let run = recording("track_split");
    let seen = Seen::new(&run, Frame::Inertial);
    let cursor = run.span().0 + 3000.0 * Unit::Second;
    let camera = Camera::towards(Focus::Body, &Vector3::new(1.0, 1.0, 1.0), 2e8);
    let eye = camera.eye(&Vector3::zeros(), (&Vector3::zeros(), 6.4e6), SIZE);
    let lines = track::lines(&run, &seen, &eye, cursor);
    let missing: Vec<_> =
        (0..lines.anchors[0].len()).filter(|k| lines.anchors[0][*k].is_none()).collect();
    assert_eq!(missing, [lines.split]);
    let [past, ahead] = &lines.near[..] else { panic!("two strips") };
    let craft = run.at(cursor)[0].position - eye.position;
    assert_eq!((past.past, past.points.last()), (true, Some(&craft)));
    assert_eq!((ahead.past, ahead.points.first()), (false, Some(&craft)));
    let vertices: Vec<_> = seen.tracks[0].vertices().collect();
    assert_eq!(vertices.len(), PIECE * lines.anchors[0].len());
    let anchor = lines.anchors[0][0].expect("kept");
    let first = eye.position + anchor + Vector3::from_column_slice(&vertices[0][..3]).cast::<f64>();
    assert!((first - run.at(run.span().0)[0].position).norm() < 1.0);
}

#[test]
fn a_revolution_is_a_period_and_the_turns_are_counted_from_the_cursor() {
    let run = recording("track_turns");
    let seen = Seen::new(&run, Frame::Inertial);
    // Before the scenario's maneuver: 2 pi (a^3 / mu)^(1/2) with a 6878 km.
    let period = 5676.81;
    let start = run.span().0;
    let [from, to] = seen.tracks[0].revolution(start + 100.0 * Unit::Second);
    assert_eq!(from, start);
    // The vertices are half a degree apart.
    assert!(((to - start).to_seconds() - 100.0 - period).abs() < period / 720.0, "{}", to - start);
    let cursor = start + 3000.0 * Unit::Second;
    let camera = Camera::towards(Focus::Craft(0), &Vector3::new(1.0, 1.0, 1.0), 300.0);
    let eye = camera.eye(&run.at(cursor)[0].position, (&Vector3::zeros(), 6.4e6), SIZE);
    let lines = track::lines(&run, &seen, &eye, cursor);
    for strip in &lines.near {
        assert_eq!(strip.points.len(), strip.turns.len());
        assert!(strip.turns.is_sorted());
        assert!(strip.turns.iter().all(|turn| if strip.past {
            *turn <= 0.0
        } else {
            *turn >= 0.0
        }));
    }
    let begin = -std::f64::consts::TAU * 3000.0 / period;
    // Within the orbit's eccentricity, 0.01, twice over.
    assert!((lines.turns[0][0] - begin).abs() < 0.04, "{}", lines.turns[0][0]);
}

#[test]
fn the_dashes_of_one_revolution_lie_on_those_of_the_next() {
    let eye = Camera::towards(Focus::Body, &Vector3::x(), 2e7).eye(
        &Vector3::zeros(),
        (&Vector3::zeros(), 6.4e6),
        [1600.0, 900.0],
    );
    for distance in [1e5, 3e6, 2e7, 1e10] {
        // Half a radian of an orbit, on three revolutions.
        let dash = |revolution: f64| {
            let from = 0.3 + revolution * TAU;
            Dash::new(State::Predicted, 3.5e6, [from, from + 0.5], distance, &eye)
        };
        let first = dash(0.0);
        assert!(first.period > 0.0);
        for later in [dash(1.0), dash(2.0)] {
            assert_eq!(later.period, first.period);
            let off = (later.phase - first.phase).rem_euclid(1.0);
            assert!(off.min(1.0 - off) < 1e-6, "{distance}: {off}");
        }
    }
}

#[test]
fn a_ground_track_is_drawn_in_the_window_and_two_revolutions_about_the_cursor_at_most() {
    let run = recording("track_stretch");
    let start = run.span().0;
    let track = &Seen::new(&run, Frame::Inertial).tracks[0];
    let stretch =
        |window: [f64; 2], at: f64| Stretch::new(track, start, window, start + at * Unit::Second);
    let near = |shown: [f64; 2], truth: [f64; 2]| {
        // The orbit is not quite a circle, and the vertices are half a degree apart.
        let off = shown.iter().zip(truth).map(|(a, b)| (a - b).abs());
        assert!(off.fold(0.0, f64::max) < 30.0, "{shown:?} {truth:?}");
    };
    // By vis-viva after the scenario's 10 m/s along track, six hours from periapsis.
    let period = 5699.34;
    let hours = stretch([40_000.0, 47_200.0], 43_600.0);
    assert_eq!((hours.drawn, hours.capped), ([40_000.0, 47_200.0], false));
    let [from, now, to] = hours.bright.expect("about the cursor");
    near([from, to], [43_600.0 - period / 2.0, 43_600.0 + period / 2.0]);
    assert_eq!(now, 43_600.0);
    let day = stretch([0.0, 86_400.0], 43_200.0);
    assert!(day.capped);
    near(day.drawn, [43_200.0 - 2.0 * period, 43_200.0 + 2.0 * period]);
    let begin = stretch([0.0, 86_400.0], 0.0);
    let bright = begin.bright.expect("about the cursor");
    assert_eq!((begin.drawn[0], bright[..2].to_vec()), (0.0, vec![0.0, 0.0]));

    // The timeline was moved off the cursor: from its nearer end, and bright only what of it is about the cursor.
    let places = track.places().map(|(at, p)| ((at - start).to_seconds(), p));
    let line = unrolled(places);
    let half = period / 2.0;
    let (first, last) = ([40_000.0, 40_000.0 + 2.0 * period], [80_000.0 - 2.0 * period, 80_000.0]);
    for (at, drawn, after, before) in [
        (0.0, first, None, None),
        (38_000.0, first, Some([40_000.0, 38_000.0 + half]), None),
        (82_000.0, last, None, Some([82_000.0 - half, 80_000.0])),
        (86_000.0, last, None, None),
    ] {
        let away = stretch([40_000.0, 80_000.0], at);
        let epochs = away.layers(&line).map(|parts| {
            let spots = parts.iter().flatten().map(|s| s.at);
            let ends = [spots.clone().reduce(f64::min)?, spots.reduce(f64::max)?];
            Some(ends)
        });
        assert_eq!(epochs[0], Some(away.drawn), "at {at}");
        for (shown, truth) in epochs.into_iter().zip([Some(drawn), after, before]) {
            assert_eq!(shown.is_some(), truth.is_some(), "at {at}: {epochs:?}");
            if let (Some(shown), Some(truth)) = (shown, truth) {
                near(shown, truth);
                assert!(shown[0] >= away.drawn[0] && shown[1] <= away.drawn[1], "{shown:?}");
            }
        }
    }
}
