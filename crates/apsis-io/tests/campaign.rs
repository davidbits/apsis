//! `write_csv` (ADR 0039, 0010): whole expected text, bit-exact numbers, errors and repeatability.
use apsis_core::{event::Shadow, force::Segment, propagator::EventFunction};
use apsis_io::campaign::{event_columns, write_csv};
use apsis_io::scenario::{DetectorKind, DetectorTerm, Format, Scenario, parse};
use apsis_io::trajectory::TrajectoryError;
use apsis_sim::campaign::{Outcome, Summary, summarize};
use apsis_sim::{random::GENERATOR, run::Detector, snapshot::digest, world::SpacecraftId};
use nalgebra::Vector6;
use sha2::{Digest, Sha256};
use std::io::{self, Write};

struct Never;
#[rustfmt::skip]
impl EventFunction for Never { fn value(&self, _: &Segment, _: f64, _: &Vector6<f64>) -> f64 { 1.0 } }

// Sorted schedule: a.m0 13:00, b.m0 14:00, a.b0 15:00, a.m1 18:00.
const TEXT: &str = r#"{"schema":2,"epoch_utc":"2025-06-01T12:00:00Z","duration_s":36000.0,"output_step_s":600.0,"frame_orientation":1,"forces":["point_mass"],"central_body":{"naif_id":399,"mu_m3_s2":398600441800000.0},"integrator":{"dop853":{"rtol":1e-12,"atol":1e-12,"max_steps":100000}},"spacecraft":[{"name":"a","dry_mass_kg":500.0,"propellant_mass_kg":100.0,"covariance":[[1.0,0,0,0,0,0],[0,1.0,0,0,0,0],[0,0,1.0,0,0,0],[0,0,0,1.0,0,0],[0,0,0,0,1.0,0],[0,0,0,0,0,1.0]],"initial_state":{"cartesian":{"position_m":[6878000.0,0.0,0.0],"velocity_m_s":[0.0,7600.0,0.0]}},"maneuvers":[{"epoch_utc":"2025-06-01T13:00:00Z","axes":"rtn","delta_v_m_s":[0.0,10.0,0.0]},{"epoch_utc":"2025-06-01T18:00:00Z","axes":"rtn","delta_v_m_s":[0.0,10.0,0.0]}],"burns":[{"start_utc":"2025-06-01T15:00:00Z","duration_s":600.0,"axes":"rtn","thrust_n":[0.0,0.0,10.0],"isp_s":300.0}]},{"name":"b","dry_mass_kg":500.0,"propellant_mass_kg":100.0,"initial_state":{"cartesian":{"position_m":[6878000.0,0.0,0.0],"velocity_m_s":[0.0,7600.0,0.0]}},"maneuvers":[{"epoch_utc":"2025-06-01T14:00:00Z","axes":"rtn","delta_v_m_s":[0.0,10.0,0.0]}]}],"monte_carlo":{"seed":7,"variations":[{"spacecraft":"a","vary":"state"},{"spacecraft":"a","vary":"dry_mass","sigma":0.01},{"spacecraft":"b","vary":"propellant","sigma":0.03},{"spacecraft":"a","maneuver":1,"vary":"magnitude","sigma":0.05},{"spacecraft":"a","maneuver":1,"vary":"pointing","sigma_deg":0.5},{"spacecraft":"a","burn":0,"vary":"start","sigma_s":2.0},{"spacecraft":"b","maneuver":0,"vary":"magnitude","sigma":0.07}]}}"#;
const INPUTS: &str = "a.dx_m,a.dy_m,a.dz_m,a.dvx_m_s,a.dvy_m_s,a.dvz_m_s,a.dry_mass,b.propellant,a.maneuver1.magnitude,a.maneuver1.pointing_a_rad,a.maneuver1.pointing_b_rad,a.burn0.start_s,b.maneuver0.magnitude";
const OUTPUTS: &str = "a.x_m,a.y_m,a.z_m,a.vx_m_s,a.vy_m_s,a.vz_m_s,a.propellant_kg,b.x_m,b.y_m,b.z_m,b.vx_m_s,b.vy_m_s,b.vz_m_s,b.propellant_kg,a.umbra.first_s,b.umbra.first_s";
// 2025-06-01T12:00:00Z in ET ns since J2000: 9283 d + 69.184 s (TT-UTC) + the TDB term; the end is 36000 s later.
const T0: &str = "802051269184893304";
const END: &str = "802087269184893304";

fn scenario() -> Scenario {
    let mut s = parse(TEXT, Format::Json).expect("parses");
    s.detectors.iter_mut().for_each(|l| l.push(Detector { id: 0, function: Box::new(Never) }));
    let kind = DetectorKind::Eclipse { body: 399, shadow: Shadow::Umbra };
    s.physics.detectors.push(DetectorTerm { name: "umbra".into(), kind });
    s
}

/// Branch k: inputs 10k + j/4 (the last constant), outputs 1000 + c/2 + [0, 100, 350][k], then two event times.
#[rustfmt::skip]
fn outcomes() -> Vec<Outcome> {
    let events = [[5.0, 7.5], [f64::NAN, 8.0], [6.0, f64::NAN]];
    let input = |k: usize, j: u32| if j == 12 { 1.0 } else { 10.0 * k as f64 + 0.25 * f64::from(j) };
    let output = |k: usize, c: u32| 1000.0 + 0.5 * f64::from(c) + [0.0, 100.0, 350.0][k];
    let inputs = |k| (0..13).map(|j| input(k, j)).collect();
    (0..3).map(|k| Outcome { inputs: inputs(k), outputs: (0..14).map(|c| output(k, c)).chain(events[k]).collect() }).collect()
}

fn written(s: &Scenario, o: &[Outcome], m: &Summary) -> (String, String) {
    let (mut b, mut t) = (vec![], vec![]);
    write_csv(&mut b, &mut t, s, s.campaign.as_ref().expect("campaign"), o, m).expect("writes");
    (String::from_utf8(b).expect("utf8"), String::from_utf8(t).expect("utf8"))
}

/// The `#` lines: digests from the library's own inputs, the rest as written in ADR 0039.
fn record(s: &Scenario) -> String {
    let hex = |b: &[u8]| b.iter().fold(String::new(), |s, x| s + &format!("{x:02x}"));
    let variations = postcard::to_allocvec(&s.campaign.as_ref().expect("campaign").variations);
    let integrators: Vec<_> = s.plan.world.config().iter().map(|c| c.integrator).collect();
    format!(
        "# apsis-campaign 1 399 1\n# generator {GENERATOR}\n# seed 7\n# count 3\n# digest {}\n# variations {}\n# t0_et_ns {T0}\n# end_et_ns {END}\n# forces {}\n# integrator {}\n# no process noise (ADR 0036)\n# |r| < 3/sqrt(n) is noise\n# not varied: maneuver epochs, isp, areas, gravity\n",
        hex(&digest(&s.plan, &s.physics).expect("digest")),
        hex(&Sha256::digest(variations.expect("encodes"))),
        serde_json::to_string(&s.physics.forces).expect("json"),
        serde_json::to_string(&integrators).expect("json"),
    )
}

#[test]
fn the_branches_file_equals_the_hand_written_text() {
    let (s, o) = (scenario(), outcomes());
    let rows = [
        "0,0.0,0.25,0.5,0.75,1.0,1.25,1.5,1.75,2.0,2.25,2.5,2.75,1.0,1000.0,1000.5,1001.0,1001.5,1002.0,1002.5,1003.0,1003.5,1004.0,1004.5,1005.0,1005.5,1006.0,1006.5,5.0,7.5\n",
        "1,10.0,10.25,10.5,10.75,11.0,11.25,11.5,11.75,12.0,12.25,12.5,12.75,1.0,1100.0,1100.5,1101.0,1101.5,1102.0,1102.5,1103.0,1103.5,1104.0,1104.5,1105.0,1105.5,1106.0,1106.5,NaN,8.0\n",
        "2,20.0,20.25,20.5,20.75,21.0,21.25,21.5,21.75,22.0,22.25,22.5,22.75,1.0,1350.0,1350.5,1351.0,1351.5,1352.0,1352.5,1353.0,1353.5,1354.0,1354.5,1355.0,1355.5,1356.0,1356.5,6.0,NaN\n",
    ];
    let want = format!("{}branch,{INPUTS},{OUTPUTS}\n{}", record(&s), rows.concat());
    assert_eq!(written(&s, &o, &summarize(&o, 2)).0, want);
    assert_eq!(event_columns(&s), [(SpacecraftId(0), 0), (SpacecraftId(1), 0)]);
}

#[test]
fn the_summary_file_has_the_hand_written_header_and_every_number_back_bit_for_bit() {
    let (s, o) = (scenario(), outcomes());
    let m = summarize(&o, 2);
    let r = INPUTS.split(',').map(|i| format!("r_{i}")).collect::<Vec<_>>().join(",");
    let q = "q0,q0.01,q0.05,q0.25,q0.5,q0.75,q0.95,q0.99,q1";
    let head = format!("column,valid,mean,sd,sem,{q},fraction,fraction_low,fraction_high,{r}\n");
    let text = written(&s, &o, &m).1;
    let body = text.strip_prefix(&record(&s)).and_then(|t| t.strip_prefix(&head)).expect("header");
    let rows: Vec<Vec<&str>> = body.lines().map(|l| l.split(',').collect()).collect();
    for ((row, name), x) in rows.iter().zip(OUTPUTS.split(',')).zip(&m.columns) {
        let sem = x.sd / (x.valid as f64).sqrt();
        let all = [x.mean, x.sd, sem].into_iter().chain(x.quantiles).chain(x.fraction);
        let want: Vec<f64> = all.chain(x.correlation.iter().copied()).collect();
        let got: Vec<f64> = row[2..].iter().map(|c| c.parse().expect("number")).collect();
        let same = |(g, w): (&f64, &f64)| g.to_bits() == w.to_bits() || g.is_nan() && w.is_nan();
        assert_eq!((row[0], row[1]), (name, x.valid.to_string().as_str()));
        assert!(got.len() == want.len() && got.iter().zip(&want).all(same), "{name}");
    }
    assert_eq!(rows.len(), 16);
    assert_eq!(rows[14][1..3], ["2", "5.5"], "the mean skips NaN");
    assert_eq!(rows[0][17 + 12], "NaN", "r of a constant input");
}

#[test]
fn a_failing_writer_gives_its_error_and_two_calls_give_equal_bytes() {
    struct Broken;
    #[rustfmt::skip]
    impl Write for Broken {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> { Err(io::Error::other("full")) }
        fn flush(&mut self) -> io::Result<()> { Ok(()) }
    }
    let (s, o) = (scenario(), outcomes());
    let (m, c) = (summarize(&o, 2), s.campaign.as_ref().expect("campaign"));
    for r in [write_csv(Broken, vec![], &s, c, &o, &m), write_csv(vec![], Broken, &s, c, &o, &m)] {
        assert!(matches!(r, Err(TrajectoryError::Io(e)) if e.to_string() == "full"));
    }
    assert_eq!(written(&s, &o, &m), written(&s, &o, &m));
}
