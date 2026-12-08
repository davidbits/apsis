//! Ephemeris against CSPICE on the pinned DE440s and `gm_de440.tpc` (ADR 0008).

use approx::assert_ulps_eq;
use apsis_core::ephemeris::{Ephemeris, EphemerisError};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::{env, path::Path, sync::Arc, thread};

const J2000: i32 = 1;
const EPOCH: f64 = 802051200.0;

fn var(name: &str) -> String {
    env::var(name).unwrap_or_else(|_| panic!("{name} is unset: run through the gate"))
}

fn load(spk: &str, gm: &str, pck: &str) -> Result<Ephemeris, EphemerisError> {
    Ephemeris::load(&[Path::new(spk)], Path::new(gm), Path::new(pck))
}

fn paths() -> [String; 3] {
    ["DE440S", "GM_DE440", "PCK00011"].map(|n| var(&format!("APSIS_DATASET_{n}")))
}

fn ephemeris() -> Ephemeris {
    let [spk, gm, pck] = paths();
    load(&spk, &gm, &pck).expect("kernels load")
}

fn frame(centre: i32) -> FrameId {
    FrameId { centre, orientation: J2000 }
}

fn et(seconds: f64) -> Epoch {
    Epoch::from_et_seconds(seconds)
}

/// Compares with a CSPICE state in km and km/s, scaled by the exact factor 1e3, to 1e-14 relative on
/// each vector norm of the difference. The ADR 0008 prototype found anise bit-identical; the allowance
/// covers the round-off of the km to m scaling and of summing SPK segments (a few 1e-16 each).
fn assert_close(got: &CartesianState, want: [f64; 6]) {
    let [position, velocity] = [0, 3].map(|i| Vector3::from_row_slice(&want[i..i + 3]) * 1e3);
    assert!((got.position - position).norm() <= 1e-14 * position.norm(), "{:?}", got.position);
    assert!((got.velocity - velocity).norm() <= 1e-14 * velocity.norm(), "{:?}", got.velocity);
}

// CSPICE N0067 (spiceypy 8.4.0), de440s.bsp: spkezr(target, et, "J2000", "NONE", observer), km and km/s.
// Rows (target, observer, state); epochs ET s, 802051200 = 2025-06-01T12:00:00 TDB, equal to ADR 0008.
type Row = (i32, i32, [f64; 6]);
#[rustfmt::skip]
const STATES: [(f64, [Row; 6]); 3] = [
    (300000000.0, [
        (301, 399, [-113884.79793504182, -342992.49532205326, -177994.24004044585, 0.927491221842734, -0.3027758445817257, -0.06607751139450331]),
        (10, 399, [-33508280.991763216, 136113403.05597916, 59008584.13780082, -28.561153356879316, -5.923009507992463, -2.5669095793480268]),
        (399, 10, [33508280.991763216, -136113403.05597916, -59008584.13780082, 28.561153356879316, 5.923009507992463, 2.5669095793480268]),
        (10, 0, [-459072.03883115435, 527190.7760741623, 226927.7587554214, -0.007912100335079355, -0.007215623882913407, -0.0029522525088326633]),
        (4, 10, [196233474.8605393, 75414042.26413721, 29290057.52793626, -8.299099539625988, 22.167240346630216, 10.391684784942685]),
        (5, 10, [564424608.0528741, -457018408.3672499, -209633724.08517554, 8.534989745359239, 9.623519392414707, 3.9171342959473345]),
    ]),
    (802051200.0, [
        (301, 399, [-302965.51149113383, 212802.98583333625, 111954.33918139213, -0.6817250569351359, -0.6559339683581068, -0.3630716537093028]),
        (10, 399, [49638467.904086575, 131521870.33171053, 57012357.20867075, -27.67380440588828, 9.038270002593357, 3.91713955655649]),
        (399, 10, [-49638467.904086575, -131521870.33171053, -57012357.20867075, 27.67380440588828, -9.038270002593357, -3.91713955655649]),
        (10, 0, [-692873.2708575027, -741443.392330534, -295239.86482147675, 0.012601378848843794, -0.0031458309022666894, -0.001607400966425716]),
        (4, 10, [-247058154.56647426, 12743182.178531822, 12508921.348440606, -0.7264504028967632, -20.102282784147985, -9.200861202905525]),
        (5, 10, [-14049334.127754655, 705753711.9185505, 302847189.3649745, -13.227397005718366, 0.22651288425296034, 0.4190674319719637]),
    ]),
    (1200000000.0, [
        (301, 399, [387669.46085880004, -79502.94110240926, -68101.72823059508, 0.26878758272458153, 0.880655753267678, 0.32517408445517154]),
        (10, 399, [49589254.83976358, -127087787.65639667, -55087145.486936316, 28.53312479664687, 9.325859495743583, 4.04142344698662]),
        (399, 10, [-49589254.83976358, 127087787.65639667, 55087145.486936316, -28.53312479664687, -9.325859495743583, -4.04142344698662]),
        (10, 0, [518879.5184287768, -946334.9872818394, -421919.53929423576, 0.013204393178039153, 0.006585208262587383, 0.002452268618378043]),
        (4, 10, [24060949.73854349, 210555032.2456076, 95929449.92516646, -23.184303176544855, 3.9239783163345385, 2.4245338923948747]),
        (5, 10, [-316486734.31369066, 655071153.2789755, 288482945.42501104, -12.115388750413446, -4.411755595903853, -1.5960896906493183]),
    ]),
];

#[test]
#[ignore = "dataset: de440s"]
fn state_matches_cspice_spkezr() {
    let ephemeris = ephemeris();
    for (seconds, rows) in STATES {
        for (body, centre, want) in rows {
            let got = ephemeris.state(body, frame(centre), et(seconds)).expect("covered");
            assert_eq!((got.epoch, got.frame), (et(seconds), frame(centre)));
            assert_close(&got, want);
        }
    }
}

// gm_de440.tpc BODY<id>_GM in km^3/s^2 as printed, times 1e9 to m^3/s^2; bodvrd reads 1 ulp low (ADR 0008).
#[test]
#[ignore = "dataset: de440s"]
fn gm_matches_gm_de440_tpc() {
    let ephemeris = ephemeris();
    let printed =
        [(10, 1.3271244004127942e11), (399, 3.9860043550702266e5), (301, 4.90280011845755e3)];
    for (body, km3) in printed.into_iter().chain([(5, 1.2671276409999998e8)]) {
        assert_ulps_eq!(ephemeris.gm(body).expect("in kernel"), km3 * 1e9, max_ulps = 1);
    }
    assert!(matches!(ephemeris.gm(12345), Err(EphemerisError::NoGm(12345))));
}

#[test]
#[ignore = "dataset: de440s"]
fn transform_adds_cspice_earth_state_and_round_trips() {
    let ephemeris = ephemeris();
    let start = CartesianState {
        epoch: et(EPOCH),
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(7e6, 1e5, -2e5),
        velocity: Vector3::new(500.0, 7500.0, 1000.0),
    };
    // spkezr(399, EPOCH, "J2000", "NONE", centre), km and km/s.
    #[rustfmt::skip]
    let earth_from = [
        (0, [-50331341.17494408, -132263313.72404106, -57307597.07349223, 27.686405784737122, -9.041415833495623, -3.9187469575229157]),
        (301, [302965.51149113383, -212802.98583333625, -111954.33918139213, 0.6817250569351359, 0.6559339683581068, 0.3630716537093028]),
    ];
    for (centre, earth) in earth_from {
        let moved = ephemeris.transform(&start, frame(centre)).expect("covered");
        assert_eq!((moved.epoch, moved.frame), (start.epoch, frame(centre)));
        assert_close(&moved, (Vector6::from(earth) + start.to_vector() / 1e3).into());
        // Round trip: about four roundings (m to km, add, km to m, subtract), each at most EPSILON/2 of the
        // centre-relative magnitude, so 4 * EPSILON * |moved|: about 1e-4 m and 2e-11 m/s at the barycentre.
        let back = ephemeris.transform(&moved, start.frame).expect("covered");
        assert_eq!((back.epoch, back.frame), (start.epoch, start.frame));
        let (dp, dv) =
            ((back.position - start.position).norm(), (back.velocity - start.velocity).norm());
        assert!(dp <= 4.0 * f64::EPSILON * moved.position.norm(), "{dp}");
        assert!(dv <= 4.0 * f64::EPSILON * moved.velocity.norm(), "{dv}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn lookups_outside_the_kernels_fail() {
    let ephemeris = ephemeris();
    // Year 1700 (about -9.5e9 s), a body the kernel lacks (Saturn, NAIF 699), ECLIPJ2000 axes (17).
    for (body, orientation, seconds) in
        [(301, J2000, -9.5e9), (699, J2000, EPOCH), (301, 17, EPOCH)]
    {
        let result = ephemeris.state(body, FrameId { centre: 399, orientation }, et(seconds));
        assert!(matches!(result, Err(EphemerisError::Lookup(_))), "{body} {orientation} {seconds}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn missing_kernel_files_fail_with_their_error() {
    let [spk, gm, pck] = paths();
    let absent = "/nonexistent/apsis-T-0032";
    assert!(matches!(load(absent, &gm, &pck), Err(EphemerisError::Kernel { .. })));
    assert!(matches!(load(&spk, absent, &pck), Err(EphemerisError::GmKernel { .. })));
}

#[test]
#[ignore = "dataset: de440s"]
fn missing_or_bad_pck_files_fail_naming_the_path() {
    let [spk, gm, _] = paths();
    // The binary SPK is not a text kernel.
    for bad in ["/nonexistent/apsis-T-0068", spk.as_str()] {
        let Err(EphemerisError::PckKernel { path, .. }) = load(&spk, &gm, bad) else {
            panic!("{bad}")
        };
        assert_eq!(path, Path::new(bad));
    }
}

// pck00011.tpc BODY<id>_RADII first value in km as printed (Sun 695700., Mars 3396.19), times 1e3 to m.
#[test]
#[ignore = "dataset: de440s"]
fn radius_matches_pck00011_tpc_and_barycentre_has_none() {
    let ephemeris = ephemeris();
    for (body, km) in [(10, 695700.0), (399, 6378.1366), (301, 1737.4), (499, 3396.19)] {
        assert_ulps_eq!(ephemeris.radius(body).expect("in kernel"), km * 1e3, max_ulps = 1);
    }
    assert!(matches!(ephemeris.radius(3), Err(EphemerisError::NoRadius(3))));
    assert!(ephemeris.gm(3).is_ok());
}

#[test]
#[ignore = "dataset: de440s"]
fn separate_loads_and_threads_give_bit_identical_states() {
    let query = |e: &Ephemeris| {
        [301, 10, 5].map(|body| e.state(body, FrameId::EARTH_J2000, et(EPOCH)).expect("covered"))
    };
    let want = query(&ephemeris());
    assert_eq!(query(&ephemeris()), want);
    let shared = Arc::new(ephemeris());
    let threads: Vec<_> = (0..4)
        .map(|_| {
            let shared = Arc::clone(&shared);
            thread::spawn(move || query(&shared))
        })
        .collect();
    for handle in threads {
        assert_eq!(handle.join().expect("thread"), want);
    }
}
