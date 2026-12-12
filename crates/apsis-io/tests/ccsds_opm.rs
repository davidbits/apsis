//! `apsis_io::ccsds` OPM reader and writer against the KVN examples of CCSDS 502.0-B-3 annex G (figures G-1 to G-4,
//! `tests/data/ccsds/opm_g*.kvn`). The figures name TOD and ITRF frames, which ADR 0041 refuses, so readable
//! variants change one line (`edit`). Expected values are typed from the figures with the exponent moved to SI, so
//! equality is exact; EME2000 is checked against the IERS 2010 frame bias (eq. 5.21) written out below.

use apsis_core::{
    estimate::Covariance,
    frame::FrameId,
    maneuver::{Axes, ImpulsiveManeuver},
    state::CartesianState,
};
use apsis_io::ccsds::{CcsdsError, Header, Opm, OpmManeuver, read_opm, write_opm};
use hifitime::{Duration, Epoch, TimeScale, Unit};
use nalgebra::{Matrix3, Matrix6, Vector3};

const G1: &str = include_str!("data/ccsds/opm_g1.kvn");
const G2: &str = include_str!("data/ccsds/opm_g2.kvn");
const G3: &str = include_str!("data/ccsds/opm_g3.kvn");
const G4: &str = include_str!("data/ccsds/opm_g4.kvn");

fn read(text: &str) -> Result<Opm, CcsdsError> {
    read_opm(text.as_bytes())
}
fn assert_close(got: &Vector3<f64>, want: &Vector3<f64>, tol: f64) {
    assert!((got - want).amax() <= tol, "{got} against {want}");
}
fn utc(y: i32, mo: u8, d: u8, h: u8, mi: u8, s: u8, ns: u32) -> Epoch {
    Epoch::from_gregorian_utc(y, mo, d, h, mi, s, ns)
}
fn line_of(text: &str, key: &str) -> usize {
    text.lines().position(|l| l.split_whitespace().next() == Some(key)).expect("reference input")
        + 1
}
/// `text` with the first line whose key is `key` replaced by `new`.
fn edit(text: &str, key: &str, new: &str) -> String {
    let n = line_of(text, key);
    text.lines()
        .enumerate()
        .map(|(i, l)| if i + 1 == n { new } else { l })
        .collect::<Vec<_>>()
        .join("\n")
}
fn frame(text: &str, name: &str) -> String {
    edit(text, "REF_FRAME", &format!("REF_FRAME = {name}"))
}
fn g2_eme2000() -> Opm {
    read(&frame(G2, "EME2000")).expect("reference input")
}
fn g4_gcrf() -> String {
    edit(&frame(G4, "GCRF"), "COV_REF_FRAME", "COV_REF_FRAME = GCRF")
}
fn field(text: &str, key: &str) -> String {
    text.lines()
        .filter_map(|l| l.split_once('='))
        .find(|(k, _)| k.trim() == key)
        .expect("reference input")
        .1
        .trim()
        .into()
}
fn written(m: &Opm) -> String {
    let mut out = Vec::new();
    write_opm(&mut out, m).expect("reference input");
    String::from_utf8(out).expect("reference input")
}
fn header(o: &str, created: Epoch, name: &str, id: &str) -> Header {
    Header { originator: o.into(), created, object_name: name.into(), object_id: id.into() }
}
/// IERS Conventions 2010 eq. 5.21, B takes GCRS to mean J2000 (a read EME2000 vector is B^T x): IERS Conventions 2010 eq. 5.21, B = R1(-eta0) R2(xi0) R3(dalpha0),
/// angles from the text below it.
fn bias() -> Matrix3<f64> {
    let arcsec = std::f64::consts::PI / 648_000.0;
    let (da, xi, eta) = (-0.0146 * arcsec, -0.016617 * arcsec, -0.0068192 * arcsec);
    let r1 = |a: f64| Matrix3::new(1.0, 0.0, 0.0, 0.0, a.cos(), a.sin(), 0.0, -a.sin(), a.cos());
    let r2 = |a: f64| Matrix3::new(a.cos(), 0.0, -a.sin(), 0.0, 1.0, 0.0, a.sin(), 0.0, a.cos());
    let r3 = |a: f64| Matrix3::new(a.cos(), a.sin(), 0.0, -a.sin(), a.cos(), 0.0, 0.0, 0.0, 1.0);
    r1(-eta) * r2(xi) * r3(da)
}
/// The covariance of G-3 and G-4 in m^2, m^2/s, m^2/s^2: the figure's lower triangle by rows, exponent moved by 6.
fn cov() -> Covariance {
    let lower: Vec<f64> =
        "3.331349476038534e2 4.618927349220216e2 6.782421679971363e2 -3.070007847730449e2 \
        -4.221234189514228e2 3.231931992380369e2 -3.34936503392263e-1 -4.686084221046758e-1 \
        2.484949578400095e-1 4.29602280558729e-4 -2.211832501084875e-1 -2.864186892102733e-1 \
        1.798098699846038e-1 2.608899201686016e-4 1.767514756338532e-4 -3.041346050686871e-1 \
        -4.989496988610662e-1 3.540310904497689e-1 1.86926319295459e-4 1.008862586240695e-4 \
        6.2244443386355e-4"
            .split_whitespace()
            .map(|x| x.parse().expect("reference input"))
            .collect();
    let at = |i: usize, j: usize| lower[i.max(j) * (i.max(j) + 1) / 2 + i.min(j)];
    Covariance::new(&Matrix6::from_fn(at)).expect("reference input")
}
/// G-3 read with `REF_FRAME = GCRF`: all of it, exact.
fn expected_g3() -> Opm {
    let state = CartesianState {
        epoch: utc(2022, 12, 18, 14, 28, 15, 117_200_000),
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(6503.514000e3, 1239.647000e3, -717.490000e3),
        velocity: Vector3::new(-0.873160e3, 8.740420e3, -4.191076e3),
    };
    Opm {
        header: header("JAXA", utc(2022, 11, 6, 9, 23, 57, 0), "OSPREY 5", "2022-999A"),
        state,
        covariance: Some(cov()),
        maneuvers: vec![],
    }
}
/// G-4 read with `REF_FRAME` and `COV_REF_FRAME` GCRF.
fn expected_g4() -> Opm {
    let mut m = expected_g3();
    m.header = header("GSOC", utc(2021, 6, 3, 5, 33, 0, 0), "EUTELSAT W4", "2021-028A");
    m.state.epoch = utc(2021, 6, 3, 0, 0, 0, 0);
    m.state.position = Vector3::new(6655.9942e3, -40218.5751e3, -82.9177e3);
    m.state.velocity = Vector3::new(3.11548208e3, 0.47042605e3, -0.00101495e3);
    m
}
/// A state whose SI values are not short decimals in km, so a divide by 1e3 and back would lose bits.
fn awkward() -> Opm {
    let mut m = expected_g3();
    m.state.position = Vector3::new(1.0 / 3.0 * 1e7, 0.1 + 0.2, -std::f64::consts::PI * 1e6);
    m.state.velocity = Vector3::new(1e-9 / 3.0, 7.123456789012345e3, -f64::MIN_POSITIVE);
    let delta_v = Vector3::new(1.0 / 7.0, -2e-3 / 3.0, 0.0);
    let burn = ImpulsiveManeuver { epoch: m.state.epoch, delta_v, axes: Axes::Inertial };
    m.maneuvers =
        vec![OpmManeuver { burn, duration: 1_500 * Unit::Millisecond, delta_mass: -1.0 / 3.0 }];
    m
}

#[test]
fn figures_in_itrf_and_tod_are_refused_by_frame() {
    for (figure, name) in [(G1, "ITRF2000"), (G2, "TOD"), (G3, "ITRF1997"), (G4, "TOD")] {
        assert!(matches!(read(figure), Err(CcsdsError::Frame(f)) if f == name), "{name}");
    }
}

#[test]
fn g3_reads_state_epoch_centre_and_covariance_exactly() {
    assert_eq!(read(&frame(G3, "GCRF")).unwrap(), expected_g3());
}

#[test]
fn g1_reads_the_state_with_no_covariance_or_maneuvers() {
    let g1 = read(&frame(G1, "GCRF")).unwrap();
    let header = header("JAXA", utc(2022, 11, 6, 9, 23, 57, 0), "OSPREY 5", "1998-999A");
    assert_eq!(
        (g1.header, g1.state, g1.covariance, g1.maneuvers.len()),
        (header, expected_g3().state, None, 0)
    );
}

#[test]
fn g4_skips_keplerian_spacecraft_and_user_defined_and_reads_the_covariance() {
    assert_eq!(read(&g4_gcrf()).unwrap(), expected_g4());
}

#[test]
fn g4_without_cov_ref_frame_reads_the_same() {
    assert_eq!(read(&edit(&g4_gcrf(), "COV_REF_FRAME", "")).unwrap(), expected_g4());
}

#[test]
fn g2_header_is_read() {
    assert_eq!(g2_eme2000().header, expected_g4().header);
}

#[test]
fn g2_state_in_eme2000_is_rotated_by_the_bias() {
    let state = g2_eme2000().state;
    assert_eq!(state.frame, FrameId::EARTH_J2000);
    assert_eq!(state.epoch, utc(2021, 6, 3, 0, 0, 0, 0));
    // The bias moves r by 3 m here; 1e-6 m and 1e-9 m/s cover the order of the three rotations (4e-7 m).
    assert_close(&state.position, &(bias().transpose() * expected_g4().state.position), 1e-6);
    assert_close(&state.velocity, &(bias().transpose() * expected_g4().state.velocity), 1e-9);
}

#[test]
fn g2_position_in_eme2000_matches_orekit() {
    // Orekit 13.1.9 `eme2000.getTransformTo(gcrf, J2000_EPOCH)` applied to the figure's r, m; 1e-3 m is its
    // printed precision (B instead of B^T would be 5.7 m off).
    let want = Vector3::new(6655991.3599, -40218575.5684, -82918.4934);
    assert_close(&g2_eme2000().state.position, &want, 1e-3);
}

#[test]
fn g2_inertial_maneuver_is_rotated_by_the_bias() {
    let first = g2_eme2000().maneuvers[0];
    assert_eq!(first.burn.epoch, utc(2021, 6, 3, 9, 0, 34, 100_000_000));
    assert_eq!(first.burn.axes, Axes::Inertial);
    assert_eq!((first.duration, first.delta_mass), (132_600 * Unit::Millisecond, -18.418));
    let dv = Vector3::new(-0.02325700e3, 0.01683160e3, -0.00893444e3);
    assert_close(&first.burn.delta_v, &(bias().transpose() * dv), 1e-9);
}

#[test]
fn g2_rtn_maneuver_is_read_exactly() {
    let rtn = ImpulsiveManeuver {
        epoch: utc(2021, 6, 5, 18, 59, 21, 0),
        delta_v: Vector3::new(0.00101500e3, -0.00187300e3, 0.0),
        axes: Axes::Rtn,
    };
    let want = OpmManeuver { burn: rtn, duration: Duration::ZERO, delta_mass: -1.469 };
    assert_eq!(g2_eme2000().maneuvers[1..], [want]);
}

#[test]
fn maneuver_with_zero_delta_mass_is_read() {
    let g2 = edit(&frame(G2, "EME2000"), "MAN_DELTA_MASS", "MAN_DELTA_MASS = 0.000 [kg]");
    assert_eq!(read(&g2).unwrap().maneuvers[0].delta_mass, 0.0);
}

#[test]
fn eme2000_covariance_is_rotated_by_the_bias_in_all_blocks() {
    let got = read(&frame(G3, "EME2000")).unwrap().covariance.unwrap().matrix();
    let b = bias();
    let block = |m: &Matrix3<f64>| {
        Matrix6::from_fn(|i, j| if i / 3 == j / 3 { m[(i % 3, j % 3)] } else { 0.0 })
    };
    let want = block(&b.transpose()) * cov().matrix() * block(&b);
    for (i, j) in (0..36).map(|k| (k / 6, k % 6)) {
        // Rounding of two 3 x 3 products is 1e-15 of sqrt(P_ii P_jj); a missing bias moves entries by 1e-7 of it.
        assert!(
            (got[(i, j)] - want[(i, j)]).abs() <= 1e-13 * (want[(i, i)] * want[(j, j)]).sqrt(),
            "{i} {j}"
        );
    }
}

#[test]
fn epoch_version_and_frame_spellings_read_equal() {
    let g3 = frame(G3, "GCRF");
    for (key, line) in [
        ("EPOCH", "EPOCH = 2022-12-18T14:28:15.1172Z"),
        ("EPOCH", "EPOCH = 2022-352T14:28:15.1172"),
        ("EPOCH", "EPOCH = 2022-12-18T14:28:15.117200000000"),
        ("CCSDS_OPM_VERS", "CCSDS_OPM_VERS = 2.0"),
        ("REF_FRAME", "REF_FRAME = ICRF"),
    ] {
        assert_eq!(read(&edit(&g3, key, line)).unwrap(), expected_g3(), "{line}");
    }
}

#[test]
fn day_of_year_epochs_read_as_their_calendar_dates() {
    let g3 = frame(G3, "GCRF");
    for (doy, date) in [
        ("2022-001T14:28:15.1172", "2022-01-01T14:28:15.1172"),
        ("2022-365T14:28:15.1172", "2022-12-31T14:28:15.1172"),
        ("2024-366T14:28:15.1172", "2024-12-31T14:28:15.1172"),
    ] {
        let read_epoch =
            |text: &str| read(&edit(&g3, "EPOCH", &format!("EPOCH = {text}"))).unwrap();
        assert_eq!(read_epoch(doy), read_epoch(date), "{doy}");
    }
}

#[test]
fn impossible_day_of_year_epochs_are_refused_with_their_line() {
    let g3 = frame(G3, "GCRF");
    for doy in ["2022-000T14:28:15.1172", "2022-366T14:28:15.1172", "2022-400T14:28:15.1172"] {
        let err = read(&edit(&g3, "EPOCH", &format!("EPOCH = {doy}"))).unwrap_err();
        assert!(
            matches!(err, CcsdsError::Kvn { line, .. } if line == line_of(&g3, "EPOCH")),
            "{doy}"
        );
    }
}

#[test]
fn time_systems_read_as_their_scales() {
    let g3 = frame(G3, "GCRF");
    for (name, scale) in [("TAI", TimeScale::TAI), ("TT", TimeScale::TT), ("GPS", TimeScale::GPST)]
    {
        let opm = read(&edit(&g3, "TIME_SYSTEM", &format!("TIME_SYSTEM = {name}"))).unwrap();
        assert_eq!(
            opm.state.epoch,
            Epoch::from_gregorian(2022, 12, 18, 14, 28, 15, 117_200_000, scale),
            "{name}"
        );
    }
}

#[test]
fn centre_names_map_to_naif_ids() {
    let g3 = frame(G3, "GCRF");
    for (name, id) in [("SUN", 10), ("EARTH", 399), ("MOON", 301), ("SOLAR SYSTEM BARYCENTER", 0)] {
        let opm = read(&edit(&g3, "CENTER_NAME", &format!("CENTER_NAME = {name}"))).unwrap();
        assert_eq!(opm.state.frame, FrameId { centre: id, orientation: 1 }, "{name}");
    }
}

#[test]
fn bad_files_are_refused_with_their_variant() {
    let (g3, g4, g2) = (frame(G3, "GCRF"), g4_gcrf(), frame(G2, "EME2000"));
    // Debug text of the expected error; `@` is the line number of the edited line.
    let cases = [
        (&g3, "ORIGINATOR", "BOGUS_KEY = 1", "Kvn { line: @,"),
        (&g3, "X", "X = 6503.5x4 [km]", "Kvn { line: @,"),
        (&g3, "X", "X = 6503.514000 [kg]", "Kvn { line: @,"),
        (&g3, "CX_X", "CX_X = 3.331349476038534e-04 [km]", "Kvn { line: @,"),
        (&g3, "EPOCH", "EPOCH = 2022-13-18T14:28:15.1172", "Kvn { line: @,"),
        (&g3, "EPOCH", "EPOCH = 2022-12-18T14:28:15.1172000001", "Kvn { line: @,"),
        (&g2, "MAN_DELTA_MASS", "MAN_DELTA_MASS = 1.469 [kg]", "Kvn { line: @,"),
        (&g3, "EPOCH", "EPOCH = 2016-12-31T23:59:60.000", "LeapSecond { line: @ }"),
        (&g3, "EPOCH", "", "Missing(\"EPOCH\")"),
        (&g3, "CCSDS_OPM_VERS", "CCSDS_OPM_VERS = 4.0", "Version(\"4.0\")"),
        (&g3, "TIME_SYSTEM", "TIME_SYSTEM = UT1", "TimeSystem(\"UT1\")"),
        (&g3, "TIME_SYSTEM", "TIME_SYSTEM = TCB", "TimeSystem(\"TCB\")"),
        (&g3, "REF_FRAME", "REF_FRAME = TEME", "Frame(\"TEME\")"),
        (&g3, "CENTER_NAME", "CENTER_NAME = KRYPTON", "Centre(\"KRYPTON\")"),
        (&g4, "COV_REF_FRAME", "COV_REF_FRAME = RTN", "CovarianceFrame(\"RTN\")"),
    ];
    for (base, key, new, want) in cases {
        let err = format!("{:?}", read(&edit(base, key, new)).unwrap_err());
        assert!(
            err.starts_with(&want.replace('@', &line_of(base, key).to_string())),
            "{new}: {err}"
        );
    }
}

#[test]
fn maneuver_frame_other_than_ref_frame_or_rtn_is_refused() {
    let g2_gcrf = read(&frame(G2, "GCRF"));
    assert!(matches!(g2_gcrf, Err(CcsdsError::ManeuverFrame(f)) if f == "EME2000"));
}

#[test]
fn xml_is_refused() {
    let xml = "<?xml version=\"1.0\"?>\n<ndm><opm id=\"CCSDS_OPM_VERS\" version=\"3.0\"/></ndm>";
    assert!(matches!(read(xml), Err(CcsdsError::Xml)));
}

#[test]
fn write_then_read_returns_the_same_opm() {
    let g1 = read(&frame(G1, "GCRF")).unwrap();
    for m in [expected_g3(), expected_g4(), g2_eme2000(), g1, awkward()] {
        assert_eq!(read(&written(&m)).unwrap(), m);
    }
}

#[test]
fn write_is_repeatable_byte_for_byte() {
    assert_eq!(written(&expected_g3()), written(&expected_g3()));
}

#[test]
fn write_states_version_3_and_tai() {
    let text = written(&expected_g3());
    assert_eq!(field(&text, "CCSDS_OPM_VERS"), "3.0");
    assert_eq!(field(&text, "TIME_SYSTEM"), "TAI");
}

#[test]
fn write_labels_the_epoch_in_tai() {
    // UTC 14:28:15 is TAI 14:28:52 in 2022 (TAI - UTC = 37 s).
    assert_eq!(field(&written(&expected_g3()), "EPOCH"), "2022-12-18T14:28:52.117200000");
}

#[test]
fn write_names_gcrf_for_earth_and_icrf_for_another_centre() {
    let mut sun = expected_g3();
    sun.state.frame.centre = 10;
    for (m, frame, centre) in [(expected_g3(), "GCRF", "EARTH"), (sun, "ICRF", "SUN")] {
        let text = written(&m);
        assert_eq!(
            (field(&text, "REF_FRAME"), field(&text, "CENTER_NAME")),
            (frame.into(), centre.into())
        );
    }
}

#[test]
fn write_refuses_a_body_fixed_frame() {
    let mut itrf = expected_g3();
    itrf.state.frame = FrameId::EARTH_ITRF93;
    let err = write_opm(Vec::new(), &itrf);
    assert!(matches!(err, Err(CcsdsError::Unwritable(f)) if f == FrameId::EARTH_ITRF93));
}

#[test]
fn write_refuses_non_finite_values() {
    let edits: [fn(&mut Opm); 4] = [
        |m| m.state.position.x = f64::NAN,
        |m| m.state.velocity.z = f64::INFINITY,
        |m| m.maneuvers[0].burn.delta_v.y = f64::NAN,
        |m| m.maneuvers[0].delta_mass = f64::NEG_INFINITY,
    ];
    for corrupt in edits {
        let mut m = awkward();
        corrupt(&mut m);
        assert!(matches!(write_opm(Vec::new(), &m), Err(CcsdsError::NonFinite)));
    }
}
