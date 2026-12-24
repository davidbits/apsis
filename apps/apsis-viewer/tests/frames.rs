//! Frames, the ground under a spacecraft and what is drawn about it, against the engine's own conversions.

mod common;

use approx::{assert_abs_diff_eq, assert_relative_eq};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::event::Shadow;
use apsis_core::frame::{FrameId, geodetic};
use apsis_core::maneuver::rtn_to_inertial;
use apsis_core::state::CartesianState;
use apsis_io::dataset;
use apsis_io::scenario::DetectorKind;
use apsis_viewer::camera::{Camera, Focus};
use apsis_viewer::events::When;
use apsis_viewer::frame::Frame;
use apsis_viewer::ground::{footprint, unrolled};
use apsis_viewer::objects::Object;
use apsis_viewer::overlay::{Now, Vector, umbras};
use apsis_viewer::recording::Recording;
use apsis_viewer::track::{self, Seen};
use common::{crowded, equipped, recorded, recording};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use std::path::Path;

fn after(run: &Recording, seconds: f64) -> Epoch {
    run.span().0 + seconds * Unit::Second
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_place_on_the_earth_is_the_engines() {
    let path = |name| dataset::locate(name).expect("fetched");
    let kernels = ["de440s", "earth_bpc"].map(path);
    let kernels: Vec<&Path> = kernels.iter().map(AsRef::as_ref).collect();
    let engine = Ephemeris::load(&kernels, &path("gm_de440"), &path("pck00011")).expect("loads");
    let run = recording("frames_fixed");
    for seconds in [0.0, 7.7, 40_000.0, 86_400.0] {
        let at = after(&run, seconds);
        let own = &run.at(at)[0];
        let (position, velocity) = (own.position, own.velocity);
        let state = CartesianState { epoch: at, frame: run.frame, position, velocity };
        let truth = engine.transform(&state, FrameId::EARTH_ITRF93).expect("covered");
        let shown = &Frame::Fixed.drawn(&run, at)[0];
        assert_abs_diff_eq!(shown.position, truth.position, epsilon = 1e-6);
        assert_abs_diff_eq!(shown.velocity, truth.velocity, epsilon = 1e-9);

        let below = geodetic(&truth.position);
        let [longitude, latitude] = unrolled([(0.0, shown.position)])[0][0].place;
        let error = [longitude - below.longitude, latitude - below.latitude];
        assert!(error.iter().all(|e| e.to_degrees().abs() < 1e-9), "{error:?}");
    }
}

#[test]
fn a_body_without_published_orientation_has_no_frame_of_its_own() {
    let moon = include_str!("../../../scenarios/leo-24h.toml")
        .replace("naif_id = 399, mu_m3_s2 = 3.986004418e14", "naif_id = 301, mu_m3_s2 = 4.9e12");
    let run = recorded(&moon, "frames_moon");
    assert_eq!(Frame::offered(&run).collect::<Vec<_>>(), [Frame::Inertial, Frame::Rtn(0)]);
    let why = Frame::Fixed.absent(&run).expect("a reason");
    assert_eq!(why, "not computed: the engine publishes no orientation of Moon");
}

#[test]
fn a_neighbour_is_seen_along_the_engines_radial_along_track_and_normal_axes() {
    let run = equipped("frames_rtn");
    let at = after(&run, 5000.0);
    let world = run.at(at);
    let (position, velocity) = (world[0].position, world[0].velocity);
    let state = CartesianState { epoch: at, frame: run.frame, position, velocity };
    let axes = rtn_to_inertial(&state).expect("an orbit");
    let shown = Frame::Rtn(0).drawn(&run, at);
    assert_eq!(shown[0].position, Vector3::zeros());
    let apart = world[1].position - position;
    assert_relative_eq!(shown[1].position, axes.tr_mul(&apart), max_relative = 1e-12);
    // It began 0.25 deg ahead, and the line there leads through it.
    assert!(shown[1].position.y > 2e4, "{}", shown[1].position);
    let seen = Seen::new(&run, Frame::Rtn(0));
    let vertex = seen.tracks[1].places().take_while(|(then, _)| *then <= at).last();
    let vertex = vertex.expect("the start").1;
    assert!((vertex - shown[1].position).norm() < 1e3);
}

#[test]
fn a_line_of_sight_is_there_only_in_its_recorded_stretch() {
    let run = equipped("frames_sight");
    let link = |seconds: f64, of: Object| {
        let at = after(&run, seconds);
        let world = run.at(at);
        let found = Now::new(&run, Frame::Inertial, at, &world).sightlines(of);
        let mut links = found.into_iter().filter(|sight| sight.detector == 1);
        links.next().map(|sight| {
            assert_eq!(sight.ends, [world[1].position, world[0].position]);
        })
    };
    // Recorded from 1000 s to 2000 s and from 3000 s to 4000 s.
    for (seconds, there) in
        [(999.0, false), (1001.0, true), (1999.0, true), (2001.0, false), (3500.0, true)]
    {
        for of in [Object::Craft(0), Object::Craft(1)] {
            assert_eq!(link(seconds, of).is_some(), there, "{seconds} s, {of:?}");
        }
        assert_eq!(link(seconds, Object::Station(0)), None);
    }
}

#[test]
fn a_maneuver_is_drawn_along_its_own_axes_from_the_place_it_was_flown_at() {
    let run = equipped("frames_push");
    let at = after(&run, 3600.0);
    let world = run.at(at);
    let now = Now::new(&run, Frame::Rtn(1), at, &world);
    let arrows = now.arrows(1, [at - 60.0 * Unit::Second, at + 60.0 * Unit::Second]);
    let push = arrows.iter().find(|arrow| arrow.what == Vector::DeltaV).expect("drawn");
    // The scenario's 2 m/s along track.
    assert_abs_diff_eq!(push.along, Vector3::y(), epsilon = 1e-9);
    assert_abs_diff_eq!(push.at, Vector3::zeros(), epsilon = 1e-3);
    assert!(push.text.contains("2.000 m/s RTN (flown: derived from the plan)"), "{}", push.text);
    let later = now.arrows(1, [at + 60.0 * Unit::Second, at + 90.0 * Unit::Second]);
    assert!(later.iter().all(|arrow| arrow.what != Vector::DeltaV));
}

#[test]
fn a_shadow_arc_is_the_recorded_umbra_and_no_more() {
    let run = crowded("frames_umbra");
    let kind = &run.physics.detectors[0].kind;
    assert!(matches!(kind, DetectorKind::Eclipse { shadow: Shadow::Umbra, .. }));
    // Falling, into the shadow, at 21.5 s and out of it at 64.5 s, and again 86 s later.
    let arcs = umbras(&run, 0, [30.0, 120.0].map(|s| after(&run, s)));
    let seconds: Vec<_> =
        arcs.iter().map(|arc| arc.map(|at| (at - run.span().0).to_seconds())).collect();
    assert_eq!(seconds.len(), 2, "{seconds:?}");
    for (shown, truth) in seconds.iter().flatten().zip([30.0, 64.5, 107.5, 120.0]) {
        assert_abs_diff_eq!(*shown, truth, epsilon = 1e-6);
    }
}

#[test]
fn the_ends_kept_for_a_shadow_arc_are_the_runs_own_places() {
    let run = crowded("frames_arc");
    let camera = Camera::towards(Focus::Body, &Vector3::x(), 2e7);
    let eye = camera.eye(&Vector3::zeros(), (&Vector3::zeros(), 6.4e6), [1600.0, 900.0]);
    for frame in [Frame::Inertial, Frame::Rtn(0)] {
        let seen = Seen::new(&run, frame);
        // The first is recorded whole, the second is cut.
        for ends in umbras(&run, 0, [0.0, 120.0].map(|s| after(&run, s))) {
            let arc = track::arc(&run, &seen, &eye, 0, ends);
            let shown = [arc[0], arc[arc.len() - 1]].map(|p| p + eye.position);
            for (shown, at) in shown.iter().zip(ends) {
                let truth = frame.drawn(&run, at)[0].position;
                assert_abs_diff_eq!(*shown, truth, epsilon = 1e-7);
            }
        }
    }
}

/// Where a recorded contact begins or ends, the spacecraft is on the edge of the station's footprint at its height.
#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_contact_begins_and_ends_on_the_edge_of_the_footprint() {
    let run = recorded(include_str!("../../../scenarios/leo-stations.toml"), "frames_mask");
    let mut edges = 0;
    for lane in &run.events.lanes {
        let (Some(detector), Some(id)) = (lane.detector, lane.craft) else { continue };
        let DetectorKind::Access(station) = &run.physics.detectors[detector].kind else { continue };
        let edge = |k: &usize| match run.events.all[*k].when {
            When::Between(edges) => edges,
            When::At(at) => [Some(at), None],
        };
        for at in lane.events.iter().flat_map(edge).flatten().take(4) {
            let place = Frame::Fixed.drawn(&run, at)[id].position;
            let edge = footprint(station, geodetic(&place).height);
            let off = edge.windows(2).map(|w| {
                let chord = w[1].1 - w[0].1;
                let share = (place - w[0].1).dot(&chord) / chord.norm_squared();
                (place - w[0].1 - chord * share.clamp(0.0, 1.0)).norm()
            });
            let off = off.fold(f64::INFINITY, f64::min);
            // Two degrees of azimuth about 2000 km away sag a few hundred metres from the arc.
            assert!(off < 1e3, "{} at {at}: {off} m", run.names[id]);
            edges += 1;
        }
    }
    assert!(edges > 4, "{edges}");
}
