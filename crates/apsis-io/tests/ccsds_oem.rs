//! `apsis_io::ccsds` OEM reader and writer against CCSDS 502.0-B-3 annex G, figures G-11 (two segments), G-12
//! (accelerations), G-13 (two covariances) in `tests/data/ccsds/oem_g*.kvn` (G-7 to G-9 are OMMs). All name EME2000
//! and UTC, which ADR 0041 accepts: none is refused. Readings in GCRF (`gcrf`) are exact against values typed from
//! the figures with the exponent moved to SI; EME2000 against the IERS 2010 frame bias and an Orekit 13.1.9 literal.

use apsis_core::{estimate::Covariance, frame::FrameId, state::CartesianState};
use apsis_io::ccsds::{CcsdsError, Header, Oem, OemSegment, read_oem};
use hifitime::{Epoch, TimeScale};
use nalgebra::{Matrix3, Matrix6, Vector3};

const G11: &str = include_str!("data/ccsds/oem_g11.kvn");
const G12: &str = include_str!("data/ccsds/oem_g12.kvn");
const G13: &str = include_str!("data/ccsds/oem_g13.kvn");
const MARS: FrameId = FrameId { centre: 4, orientation: 1 };
const COV_FRAME: &str = "COV_REF_FRAME = EME2000";
/// The epochs of G-12's first, second, third and last data line, and the six numbers of its first line.
const T0: &str = "2019-12-18T12:00:00.331";
const T1: &str = "2019-12-18T12:01:00.331";
const T2: &str = "2019-12-18T12:02:00.331";
const TN: &str = "2019-12-28T21:28:00.331";
const REST: &str = " 2789.6 -280.0 -1746.8 4.73 -2.50 -1.04";

fn read(text: &str) -> Result<Oem, CcsdsError> {
    read_oem(text.as_bytes())
}
fn ok(text: &str) -> Oem {
    read(text).expect("reference input")
}
/// The Debug text of the error `text` is refused with.
fn refusal(text: &str) -> String {
    format!("{:?}", read(text).expect_err("a refused input"))
}
fn gcrf(text: &str) -> String {
    text.replace("EME2000", "GCRF")
}
fn line_of(text: &str, key: &str) -> usize {
    text.lines().position(|l| l.split_whitespace().next() == Some(key)).expect("reference input")
        + 1
}
/// `text` with the first line whose first word is `key` replaced by `new`.
fn edit(text: &str, key: &str, new: &str) -> String {
    let n = line_of(text, key);
    let lines = text.lines().enumerate();
    lines.map(|(i, l)| if i + 1 == n { new } else { l }).collect::<Vec<_>>().join("\n")
}
fn utc(y: i32, mo: u8, d: u8, h: u8, mi: u8, s: u8, ns: u32) -> Epoch {
    Epoch::from_gregorian_utc(y, mo, d, h, mi, s, ns)
}
fn at(epoch: Epoch, v: [f64; 6]) -> CartesianState {
    let (position, velocity) =
        (Vector3::from_column_slice(&v[..3]), Vector3::from_column_slice(&v[3..]));
    CartesianState { epoch, frame: MARS, position, velocity }
}
fn header(created: Epoch, id: &str) -> Header {
    let (originator, object_name) = ("NASA/JPL".into(), "MARS GLOBAL SURVEYOR".into());
    Header { originator, created, object_name, object_id: id.into() }
}
/// State count, first and last state, covariance count.
fn ends(s: &OemSegment) -> (usize, [CartesianState; 2], usize) {
    (s.states.len(), [s.states[0], s.states[s.states.len() - 1]], s.covariances.len())
}
fn assert_close(got: &Vector3<f64>, want: &Vector3<f64>, tol: f64) {
    assert!((got - want).amax() <= tol, "{got} against {want}");
}
/// IERS Conventions 2010 eq. 5.21: B = R1(-eta0) R2(xi0) R3(dalpha0) takes GCRS to mean J2000, so a read EME2000
/// vector is B^T x. Angles from the text below the equation, arcsec.
fn bias() -> Matrix3<f64> {
    let arcsec = std::f64::consts::PI / 648_000.0;
    let (da, xi, eta) = (-0.0146 * arcsec, -0.016617 * arcsec, -0.0068192 * arcsec);
    let r1 = |a: f64| Matrix3::new(1.0, 0.0, 0.0, 0.0, a.cos(), a.sin(), 0.0, -a.sin(), a.cos());
    let r2 = |a: f64| Matrix3::new(a.cos(), 0.0, -a.sin(), 0.0, 1.0, 0.0, a.sin(), 0.0, a.cos());
    let r3 = |a: f64| Matrix3::new(a.cos(), a.sin(), 0.0, -a.sin(), a.cos(), 0.0, 0.0, 0.0, 1.0);
    r1(-eta) * r2(xi) * r3(da)
}
/// The lower triangle by rows, as the figure prints it, in SI (exponent moved by 6).
fn cov(lower: [f64; 21]) -> Covariance {
    let entry = |i: usize, j: usize| lower[i.max(j) * (i.max(j) + 1) / 2 + i.min(j)];
    Covariance::new(&Matrix6::from_fn(entry)).expect("reference input")
}
/// The first and last state of the second block of G-11 and of G-13 (km to m by the exponent).
#[rustfmt::skip]
fn tcm3() -> [CartesianState; 2] {
    [at(utc(2019, 12, 28, 21, 29, 7, 267_000_000), [-2432.166e3, -63.042e3, 1742.754e3, 7.33702e3, -3.495867e3, -1.041945e3]),
     at(utc(2019, 12, 30, 1, 28, 2, 267_000_000), [2164.375e3, 1115.811e3, -688.131e3, -3.53328e3, -2.88452e3, 0.88535e3])]
}
#[rustfmt::skip]
fn g13_covariances() -> [(Epoch, Covariance); 2] {
    [(utc(2019, 12, 28, 21, 29, 7, 267_000_000), cov([3.3313494e2, 4.6189273e2, 6.7824216e2, -3.0700078e2, -4.2212341e2, 3.2319319e2, -3.3493650e-1, -4.6860842e-1, 2.4849495e-1, 4.2960228e-4, -2.2118325e-1, -2.8641868e-1, 1.7980986e-1, 2.6088992e-4, 1.7675147e-4, -3.0413460e-1, -4.9894969e-1, 3.5403109e-1, 1.8692631e-4, 1.0088625e-4, 6.2244443e-4])),
     (utc(2019, 12, 29, 21, 0, 0, 0), cov([3.4424505e2, 4.5078162e2, 6.8935327e2, -3.0600067e2, -4.1101230e2, 3.3420420e2, -3.2382549e-1, -4.5750731e-1, 2.3738384e-1, 4.3071339e-4, -2.1007214e-1, -2.7530757e-1, 1.6870875e-1, 2.5077881e-4, 1.8786258e-4, -3.0302350e-1, -4.8783858e-1, 3.4302008e-1, 1.7581520e-4, 1.0077514e-4, 6.2244443e-4]))]
}

#[test]
fn figures_are_read_exactly_with_their_first_and_last_states() {
    #[rustfmt::skip]
    let g11 = [at(utc(2019, 12, 18, 12, 0, 0, 331_000_000), [2789.619e3, -280.045e3, -1746.755e3, 4.73372e3, -2.49586e3, -1.04195e3]),
               at(utc(2019, 12, 28, 21, 28, 0, 331_000_000), [-3881.024e3, 563.959e3, -682.773e3, -3.28827e3, -3.66735e3, 1.63861e3])];
    // G-12 has nine numbers per line: the accelerations are skipped.
    #[rustfmt::skip]
    let g12 = [at(utc(2019, 12, 18, 12, 0, 0, 331_000_000), [2789.6e3, -280.0e3, -1746.8e3, 4.73e3, -2.50e3, -1.04e3]),
               at(utc(2019, 12, 28, 21, 28, 0, 331_000_000), [-3881.0e3, 564.0e3, -682.8e3, -3.29e3, -3.67e3, 1.64e3])];
    let created = utc(2019, 11, 4, 17, 22, 31, 0);
    let want = [
        (
            G11,
            header(utc(1996, 11, 4, 17, 22, 31, 0), "1996-062A"),
            vec![(4, g11, 0), (4, tcm3(), 0)],
        ),
        (G12, header(created, "1996-028A"), vec![(4, g12, 0)]),
        (G13, header(created, "1996-062A"), vec![(4, tcm3(), 2)]),
    ];
    for (figure, header, segments) in want {
        let oem = ok(&gcrf(figure));
        assert_eq!(oem.header, header);
        assert_eq!(oem.segments.iter().map(ends).collect::<Vec<_>>(), segments);
    }
}

#[test]
fn g13_covariances_are_read_with_epochs_in_si_in_lower_triangle_order() {
    assert_eq!(ok(&gcrf(G13)).segments[0].covariances, g13_covariances());
}

#[test]
fn covariance_frame_absent_reads_as_the_reference_frame() {
    let absent = G13.lines().filter(|l| !l.starts_with("COV_REF_FRAME")).collect::<Vec<_>>();
    assert_eq!(ok(&absent.join("\n")), ok(G13));
}

#[test]
fn covariance_frame_other_than_the_reference_frame_is_refused_in_any_block() {
    let last = G13.rfind(COV_FRAME).expect("reference input");
    let second = format!("{}COV_REF_FRAME = RTN{}", &G13[..last], &G13[last + COV_FRAME.len()..]);
    let first = G13.replacen(COV_FRAME, "COV_REF_FRAME = RTN", 1);
    for (text, name) in
        [(first, "RTN"), (second, "RTN"), (G13.replace(COV_FRAME, "COV_REF_FRAME = GCRF"), "GCRF")]
    {
        assert_eq!(refusal(&text), format!("CovarianceFrame(\"{name}\")"));
    }
}

#[test]
fn epochs_are_read_in_the_time_system_of_the_file() {
    let scales = [("TAI", TimeScale::TAI), ("TT", TimeScale::TT), ("GPS", TimeScale::GPST)];
    for (name, scale) in scales.into_iter().chain([("TDB", TimeScale::ET)]) {
        let oem = ok(&G12.replace("= UTC", &format!("= {name}")));
        let want = [(12, 18, 12, 0), (12, 28, 21, 28)]
            .map(|(mo, d, h, mi)| Epoch::from_gregorian(2019, mo, d, h, mi, 0, 331_000_000, scale));
        assert_eq!(ends(&oem.segments[0]).1.map(|s| s.epoch), want, "{name}");
    }
}

#[test]
fn version_frame_and_day_of_year_spellings_read_equal() {
    let base = gcrf(G12);
    for (key, line) in [
        ("CCSDS_OEM_VERS", "CCSDS_OEM_VERS = 2.0".to_string()),
        ("REF_FRAME", "REF_FRAME = ICRF".into()),
        ("START_TIME", "START_TIME = 2019-352T12:00:00.331000000Z".into()),
        (T0, format!("2019-352T12:00:00.331Z{REST} 0.008 0.001 -0.159")),
    ] {
        assert_eq!(ok(&edit(&base, key, &line)), ok(&base), "{line}");
    }
}

#[test]
fn eme2000_states_are_rotated_by_the_bias() {
    let states = |m: &Oem| m.segments.iter().flat_map(|s| s.states.clone()).collect::<Vec<_>>();
    for (e, g) in states(&ok(G11)).iter().zip(states(&ok(&gcrf(G11)))) {
        // B moves r by 0.3 to 4 m here; 1e-6 m and 1e-9 m/s cover the rounding of three rotations (4e-7 m).
        assert_eq!((e.frame, e.epoch), (MARS, g.epoch));
        assert_close(&e.position, &(bias().transpose() * g.position), 1e-6);
        assert_close(&e.velocity, &(bias().transpose() * g.velocity), 1e-9);
    }
}

#[test]
fn eme2000_state_matches_orekit() {
    // The r and v of OPM figure G-2 (`g2_position_in_eme2000_matches_orekit`, ccsds_opm.rs) as G-12's first line.
    // Orekit 13.1.9 `eme2000.getTransformTo(gcrf, J2000_EPOCH)` applied to r, m; 1e-3 m is its printed precision
    // (B instead of B^T would be 5.7 m off).
    let line = format!("{T0} 6655.9942 -40218.5751 -82.9177 3.11548208 0.47042605 -0.00101495");
    let got = ok(&edit(G12, T0, &line)).segments[0].states[0];
    assert_close(&got.position, &Vector3::new(6655991.3599, -40218575.5684, -82918.4934), 1e-3);
}

#[test]
fn eme2000_covariances_are_rotated_by_the_bias_in_all_blocks() {
    let b = Matrix6::from_fn(|i, j| if i / 3 == j / 3 { bias()[(i % 3, j % 3)] } else { 0.0 });
    for ((_, got), (_, plain)) in ok(G13).segments[0].covariances.iter().zip(g13_covariances()) {
        let (got, want) = (got.matrix(), b.transpose() * plain.matrix() * b);
        for (i, j) in (0..36).map(|k| (k / 6, k % 6)) {
            // Rounding of two 3 x 3 products is 1e-15 of sqrt(P_ii P_jj); a missing bias moves entries by 1e-7 of it.
            let tol = 1e-13 * (want[(i, i)] * want[(j, j)]).sqrt();
            assert!((got[(i, j)] - want[(i, j)]).abs() <= tol, "{i} {j}");
        }
    }
}
