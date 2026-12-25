//! The campaign files (ADR 0039, 0010, 0057): whole expected text, bit-exact numbers, errors and repeatability.
use apsis_core::{event::Shadow, force::Segment, propagator::EventFunction, subsystem};
use apsis_io::campaign::{SPREAD_VERSION, write_spread_csv};
use apsis_io::campaign::{Spreads, event_columns, read_spread, spread_path, write_csv};
use apsis_io::record::RecordError;
use apsis_io::scenario::{ConstraintKind, ConstraintTerm, DetectorKind, DetectorTerm};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_io::trajectory::TrajectoryError;
use apsis_sim::campaign::{Outcome, Spread, Summary, summarize};
use apsis_sim::world::SpacecraftId;
use apsis_sim::{constraint::Level, random::GENERATOR, run::Detector, snapshot::digest};
use nalgebra::Vector6;
use sha2::{Digest, Sha256};
use std::{fs, io, io::Write, path::Path, path::PathBuf};

struct Broken;
#[rustfmt::skip]
impl Write for Broken {
    fn write(&mut self, _: &[u8]) -> io::Result<usize> { Err(io::Error::other("full")) }
    fn flush(&mut self) -> io::Result<()> { Ok(()) }
}

struct Never;
#[rustfmt::skip]
impl EventFunction for Never { fn value(&self, _: &Segment, _: f64, _: &Vector6<f64>) -> f64 { 1.0 } }

// Sorted schedule: a.m0 13:00, b.m0 14:00, a.b0 15:00, a.m1 18:00.
const TEXT: &str = r#"{"schema":2,"epoch_utc":"2025-06-01T12:00:00Z","duration_s":36000.0,"output_step_s":600.0,"frame_orientation":1,"forces":["point_mass"],"central_body":{"naif_id":399,"mu_m3_s2":398600441800000.0},"integrator":{"dop853":{"rtol":1e-12,"atol":1e-12,"max_steps":100000}},"spacecraft":[{"name":"a","dry_mass_kg":500.0,"propellant_mass_kg":100.0,"covariance":[[1.0,0,0,0,0,0],[0,1.0,0,0,0,0],[0,0,1.0,0,0,0],[0,0,0,1.0,0,0],[0,0,0,0,1.0,0],[0,0,0,0,0,1.0]],"initial_state":{"cartesian":{"position_m":[6878000.0,0.0,0.0],"velocity_m_s":[0.0,7600.0,0.0]}},"maneuvers":[{"epoch_utc":"2025-06-01T13:00:00Z","axes":"rtn","delta_v_m_s":[0.0,10.0,0.0]},{"epoch_utc":"2025-06-01T18:00:00Z","axes":"rtn","delta_v_m_s":[0.0,10.0,0.0]}],"burns":[{"start_utc":"2025-06-01T15:00:00Z","duration_s":600.0,"axes":"rtn","thrust_n":[0.0,0.0,10.0],"isp_s":300.0}]},{"name":"b","dry_mass_kg":500.0,"propellant_mass_kg":100.0,"initial_state":{"cartesian":{"position_m":[6878000.0,0.0,0.0],"velocity_m_s":[0.0,7600.0,0.0]}},"maneuvers":[{"epoch_utc":"2025-06-01T14:00:00Z","axes":"rtn","delta_v_m_s":[0.0,10.0,0.0]}]}],"monte_carlo":{"seed":7,"variations":[{"spacecraft":"a","vary":"state"},{"spacecraft":"a","vary":"dry_mass","sigma":0.01},{"spacecraft":"b","vary":"propellant","sigma":0.03},{"spacecraft":"a","maneuver":1,"vary":"magnitude","sigma":0.05},{"spacecraft":"a","maneuver":1,"vary":"pointing","sigma_deg":0.5},{"spacecraft":"a","burn":0,"vary":"start","sigma_s":2.0},{"spacecraft":"b","maneuver":0,"vary":"magnitude","sigma":0.07}]}}"#;
const INPUTS: &str = "a.dx_m,a.dy_m,a.dz_m,a.dvx_m_s,a.dvy_m_s,a.dvz_m_s,a.dry_mass,b.propellant,a.maneuver1.magnitude,a.maneuver1.pointing_a_rad,a.maneuver1.pointing_b_rad,a.burn0.start_s,b.maneuver0.magnitude";
const OUTPUTS: &str = "a.x_m,a.y_m,a.z_m,a.vx_m_s,a.vy_m_s,a.vz_m_s,a.propellant_kg,b.x_m,b.y_m,b.z_m,b.vx_m_s,b.vy_m_s,b.vz_m_s,b.propellant_kg,a.umbra.first_s,b.umbra.first_s";
const SUMMARY: [&str; 16] = [
    "a.x_m,3,1010.0,10.0,5.773502691896258,1000.0,1000.2,1001.0,1005.0,1010.0,1015.0,1019.0,1019.8,1020.0,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "a.y_m,3,1010.5,10.0,5.773502691896258,1000.5,1000.7,1001.5,1005.5,1010.5,1015.5,1019.5,1020.3,1020.5,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "a.z_m,3,1011.0,10.0,5.773502691896258,1001.0,1001.2,1002.0,1006.0,1011.0,1016.0,1020.0,1020.8,1021.0,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "a.vx_m_s,3,1011.5,10.0,5.773502691896258,1001.5,1001.7,1002.5,1006.5,1011.5,1016.5,1020.5,1021.3,1021.5,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "a.vy_m_s,3,1012.0,10.0,5.773502691896258,1002.0,1002.2,1003.0,1007.0,1012.0,1017.0,1021.0,1021.8,1022.0,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "a.vz_m_s,3,1012.5,10.0,5.773502691896258,1002.5,1002.7,1003.5,1007.5,1012.5,1017.5,1021.5,1022.3,1022.5,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "a.propellant_kg,3,1013.0,10.0,5.773502691896258,1003.0,1003.2,1004.0,1008.0,1013.0,1018.0,1022.0,1022.8,1023.0,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.x_m,3,1013.5,10.0,5.773502691896258,1003.5,1003.7,1004.5,1008.5,1013.5,1018.5,1022.5,1023.3,1023.5,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.y_m,3,1014.0,10.0,5.773502691896258,1004.0,1004.2,1005.0,1009.0,1014.0,1019.0,1023.0,1023.8,1024.0,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.z_m,3,1014.5,10.0,5.773502691896258,1004.5,1004.7,1005.5,1009.5,1014.5,1019.5,1023.5,1024.3,1024.5,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.vx_m_s,3,1015.0,10.0,5.773502691896258,1005.0,1005.2,1006.0,1010.0,1015.0,1020.0,1024.0,1024.8,1025.0,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.vy_m_s,3,1015.5,10.0,5.773502691896258,1005.5,1005.7,1006.5,1010.5,1015.5,1020.5,1024.5,1025.3,1025.5,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.vz_m_s,3,1016.0,10.0,5.773502691896258,1006.0,1006.2,1007.0,1011.0,1016.0,1021.0,1025.0,1025.8,1026.0,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.propellant_kg,3,1016.5,10.0,5.773502691896258,1006.5,1006.7,1007.5,1011.5,1016.5,1021.5,1025.5,1026.3,1026.5,1.0,0.4385029681293942,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "a.umbra.first_s,2,5.5,0.7071067811865476,0.5,5.0,5.01,5.05,5.25,5.5,5.75,5.95,5.99,6.0,0.6666666666666666,0.20765960074271794,0.9385080553004134,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
    "b.umbra.first_s,2,7.75,0.3535533905932738,0.25,7.5,7.505,7.525,7.625,7.75,7.875,7.975,7.995,8.0,0.6666666666666666,0.20765960074271794,0.9385080553004134,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,NaN\n",
];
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

/// Branch k: inputs 10k + j/4 (the last constant), outputs 1000 + c/2 + [0, 10, 20][k], then two event times.
#[rustfmt::skip]
fn outcomes() -> Vec<Outcome> {
    let events = [[5.0, 7.5], [f64::NAN, 8.0], [6.0, f64::NAN]];
    let input = |k: usize, j: u32| if j == 12 { 1.0 } else { 10.0 * k as f64 + 0.25 * f64::from(j) };
    let output = |k: usize, c: u32| 1000.0 + 0.5 * f64::from(c) + [0.0, 10.0, 20.0][k];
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
        "1,10.0,10.25,10.5,10.75,11.0,11.25,11.5,11.75,12.0,12.25,12.5,12.75,1.0,1010.0,1010.5,1011.0,1011.5,1012.0,1012.5,1013.0,1013.5,1014.0,1014.5,1015.0,1015.5,1016.0,1016.5,NaN,8.0\n",
        "2,20.0,20.25,20.5,20.75,21.0,21.25,21.5,21.75,22.0,22.25,22.5,22.75,1.0,1020.0,1020.5,1021.0,1021.5,1022.0,1022.5,1023.0,1023.5,1024.0,1024.5,1025.0,1025.5,1026.0,1026.5,6.0,NaN\n",
    ];
    let want = format!("{}branch,{INPUTS},{OUTPUTS}\n{}", record(&s), rows.concat());
    assert_eq!(written(&s, &o, &summarize(&o, 2)).0, want);
    assert_eq!(event_columns(&s), [(SpacecraftId(0), 0), (SpacecraftId(1), 0)]);
}

#[test]
fn each_constraint_adds_its_margin_in_the_margins_files_unit_and_its_violation_start() {
    let mut s = scenario();
    let terms = [
        ("floor", ConstraintKind::Band(Level::Altitude(6.4e6), 3e5, f64::INFINITY)),
        ("dod", ConstraintKind::Band(Level::Subsystem(subsystem::Quantity::Energy), 1.0, 2.0)),
        ("silence", ConstraintKind::LongestGap(vec![], 600.0)),
    ];
    s.physics.constraints = terms
        .map(|(name, kind)| ConstraintTerm { name: name.into(), spacecraft: SpacecraftId(1), kind })
        .into();
    let mut o = outcomes();
    for b in &mut o {
        b.outputs.extend([1.5, f64::NAN, 2.5, 0.0, -3.5, 4.0]);
    }
    let (branches, summary) = written(&s, &o, &summarize(&o, 2));
    let names = "floor.margin_m,floor.violated_s,dod.margin_J,dod.violated_s,silence.margin_s,silence.violated_s";
    let mut rows = branches.lines().filter(|l| !l.starts_with('#'));
    assert_eq!(rows.next(), Some(&*format!("branch,{INPUTS},{OUTPUTS},{names}")));
    assert!(rows.all(|l| l.ends_with(",1.5,NaN,2.5,0.0,-3.5,4.0")));
    let columns = summary.lines().filter(|l| !l.starts_with('#')).skip(1);
    let got: Vec<_> = columns.filter_map(|l| l.split(',').next()).collect();
    assert_eq!(got.join(","), format!("{OUTPUTS},{names}"));
}

#[test]
#[ignore = "dataset: de440s"]
fn a_command_and_a_failure_are_not_counted_in_an_event_column_name() {
    let acts = r#""subsystems":{"modes":[{"name":"m"}]},"commands":[{"epoch_utc":"2025-06-01T12:30:00Z","mode":"m"}],"failures":[{"epoch_utc":"2025-06-01T12:30:00Z","off":"thruster"}],"maneuvers""#;
    let ephemeris = r#""ephemeris":{"kernels":["de440s"],"gm":"gm_de440","pck":"pck00011"},"central_body":{"naif_id":399}"#;
    let text = TEXT.replacen(r#""maneuvers""#, acts, 1).replacen(
        r#""central_body":{"naif_id":399,"mu_m3_s2":398600441800000.0}"#,
        ephemeris,
        1,
    );
    let mut s = parse(&text, Format::Json).expect("parses");
    s.detectors.iter_mut().for_each(|l| l.push(Detector { id: 0, function: Box::new(Never) }));
    let kind = DetectorKind::Eclipse { body: 399, shadow: Shadow::Umbra };
    s.physics.detectors.push(DetectorTerm { name: "umbra".into(), kind });
    let o = outcomes();
    let written = written(&s, &o, &summarize(&o, 2)).0;
    let header = written.lines().find(|l| !l.starts_with('#'));
    assert_eq!(header, Some(&*format!("branch,{INPUTS},{OUTPUTS}")));
}

#[test]
fn the_summary_file_has_the_hand_written_header_and_every_number_back_bit_for_bit() {
    let (s, o) = (scenario(), outcomes());
    let m = summarize(&o, 2);
    let r = INPUTS.split(',').map(|i| format!("r_{i}")).collect::<Vec<_>>().join(",");
    let q = "q0,q0.01,q0.05,q0.25,q0.5,q0.75,q0.95,q0.99,q1";
    let head = format!("column,valid,mean,sd,sem,{q},fraction,fraction_low,fraction_high,{r}\n");
    let text = written(&s, &o, &m).1;
    assert_eq!(text, format!("{}{head}{}", record(&s), SUMMARY.concat()));
    let body = text.strip_prefix(&record(&s)).and_then(|t| t.strip_prefix(&head)).expect("header");
    let rows: Vec<Vec<&str>> = body.lines().map(|l| l.split(',').collect()).collect();
    for ((row, name), x) in rows.iter().zip(OUTPUTS.split(',')).zip(&m.columns) {
        let all = [x.mean, x.sd].into_iter().chain(x.quantiles).chain(x.fraction);
        let want: Vec<f64> = all.chain(x.correlation.iter().copied()).collect();
        let mut got: Vec<f64> = row[2..].iter().map(|c| c.parse().expect("number")).collect();
        got.remove(2); // sem: only in the text
        let same = |(g, w): (&f64, &f64)| g.to_bits() == w.to_bits() || g.is_nan() && w.is_nan();
        assert_eq!((row[0], row[1]), (name, x.valid.to_string().as_str()));
        assert!(got.len() == want.len() && got.iter().zip(&want).all(same), "{name}");
    }
}

#[test]
fn a_failing_writer_gives_its_error_and_two_calls_give_equal_bytes() {
    let (s, o) = (scenario(), outcomes());
    let (m, c) = (summarize(&o, 2), s.campaign.as_ref().expect("campaign"));
    for r in [write_csv(Broken, vec![], &s, c, &o, &m), write_csv(vec![], Broken, &s, c, &o, &m)] {
        assert!(matches!(r, Err(TrajectoryError::Io(e)) if e.to_string() == "full"));
    }
    assert_eq!(written(&s, &o, &m), written(&s, &o, &m));
}

/// Two samples of `a` and `b`, and the spread of `n` branches, branch k off by (k + 1)(i + 1) / 3 in component
/// i of state j = 0..4.
fn spread(s: &Scenario, n: u32) -> (Vec<hifitime::Epoch>, Spread) {
    let world = s.plan.world.state();
    let t0 = world.spacecraft[0].orbit.epoch;
    let mut spread = Spread::new(vec![world.clone(); 2]);
    for k in 0..n {
        let branch: Vec<_> = (0..4)
            .map(|j| {
                let y = world.spacecraft[j % 2].orbit.to_vector();
                y + Vector6::from_fn(|i, _| {
                    f64::from(k + 1) * [1.0, 2.0, 3.0, 4.0, 5.0, 6.0][i] / 3.0
                })
            })
            .collect();
        spread.add(&branch);
    }
    (vec![t0, t0 + hifitime::Unit::Second * 600.0], spread)
}

fn spread_text(s: &Scenario, n: u32) -> String {
    let (epochs, spread) = spread(s, n);
    let mut out = vec![];
    write_spread_csv(&mut out, s, n as usize, &epochs, &spread).expect("writes");
    String::from_utf8(out).expect("utf8")
}

fn file(name: &str, text: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}.spread.csv"));
    fs::write(&path, text).expect("write");
    path
}

fn read(name: &str, text: &str) -> Result<Option<Spreads>, RecordError> {
    read_spread(&scenario(), &file(name, text))
}

fn error(name: &str, text: &str) -> String {
    match read(name, text) {
        Err(RecordError::File { source, .. }) => source.to_string(),
        other => panic!("{name}: {other:?}"),
    }
}

#[test]
fn the_spread_file_states_its_plan_and_reads_back_bit_for_bit() {
    let s = scenario();
    let text = spread_text(&s, 3);
    let digest = digest(&s.plan, &s.physics).expect("digest");
    let digest = digest.iter().fold(String::new(), |s, x| s + &format!("{x:02x}"));
    let first = format!("# apsis-spread 1 {} {digest} 399 1 3", apsis_sim::snapshot::VERSION);
    let columns = "et_ns,spacecraft,dx_m,dy_m,dz_m,dvx_m_s,dvy_m_s,dvz_m_s,c11,c12,c13,c14,c15,c16,c22,c23,c24,c25,c26,c33,c34,c35,c36,c44,c45,c46,c55,c56,c66";
    assert_eq!(text.lines().take(2).collect::<Vec<_>>(), [first.as_str(), columns]);
    assert!(text.lines().nth(2).is_some_and(|l| l.starts_with(&format!("{T0},a,"))));
    let got = read("round", &text).expect("reads").expect("there");
    let (epochs, spread) = spread(&s, 3);
    assert_eq!((got.branches, got.checked, got.rows.len()), (3, true, 4));
    assert_eq!(got.frame, s.plan.world.state().spacecraft[0].orbit.frame);
    for (row, (k, id)) in got.rows.iter().zip([(0, 0), (0, 1), (1, 0), (1, 1)]) {
        let id = SpacecraftId(id);
        let (mean, covariance) = spread.at(k, id).expect("3 branches");
        assert_eq!((row.spacecraft, row.epoch), (id, epochs[k]));
        let bits = |x: &[f64]| x.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(row.mean.as_slice()), bits(mean.as_slice()));
        assert_eq!(bits(row.covariance.matrix().as_slice()), bits(covariance.as_slice()));
    }
}

#[test]
fn a_sample_with_under_two_branches_has_no_row() {
    let text = spread_text(&scenario(), 1);
    assert_eq!(text.lines().count(), 2);
    assert_eq!(read("one", &text).expect("reads").expect("there").rows.len(), 0);
}

#[test]
fn a_cut_or_malformed_spread_file_names_its_line() {
    let text = spread_text(&scenario(), 2);
    let lines: Vec<_> = text.lines().collect();
    let first: Vec<_> = lines[0].split(' ').collect();
    let with = |i: usize, field: &str| {
        let mut first = first.clone();
        first[i] = field;
        text.replacen(lines[0], &first.join(" "), 1)
    };
    let cut = &text[..text.len() - 1];
    let cases = [
        (cut.to_owned(), 6),
        (with(2, "x"), 1),
        (with(3, "x"), 1),
        (with(4, &"0".repeat(63)), 1),
        (with(4, &"g".repeat(64)), 1),
        (with(5, "x"), 1),
        (with(6, "x"), 1),
        (with(7, "x"), 1),
        (with(7, "2 2"), 1),
        (text.replacen("dx_m", "x_m", 1), 2),
        (text.replacen(lines[3], &format!("{},0", lines[3]), 1), 4),
        (text.replacen(lines[3], &lines[3].replacen(",b,", ",b,x", 1), 1), 4),
    ];
    for (i, (bad, line)) in cases.iter().enumerate() {
        assert_eq!(error("bad", bad), format!("line {line} is cut or malformed"), "case {i}");
    }
    let unknown = text.replacen(",b,", ",c,", 1);
    assert!(error("name", &unknown).ends_with("c at line 4"));
    assert_eq!(error("tag", "# apsis-outcomes 1\n"), "not an Apsis trajectory");
}

#[test]
fn another_version_plan_or_snapshot_version_is_told_apart_and_a_missing_file_is_none() {
    let s = scenario();
    let text = spread_text(&s, 2);
    let tag = format!("# apsis-spread {SPREAD_VERSION} {}", apsis_sim::snapshot::VERSION);
    let next = text.replacen("# apsis-spread 1", "# apsis-spread 2", 1);
    assert_eq!(error("version", &next), "unsupported trajectory version 2");
    let digest = text.split(' ').nth(4).expect("digest");
    let other = text.replacen(digest, &"0".repeat(64), 1);
    assert!(error("plan", &other).starts_with("not a run of this scenario"));
    let older = format!("# apsis-spread 1 {}", apsis_sim::snapshot::VERSION - 1);
    let older = read("older", &other.replacen(&tag, &older, 1)).expect("reads").expect("there");
    assert!(!older.checked);
    let none = spread_path(Path::new(env!("CARGO_TARGET_TMPDIR")).join("none.csv").as_path());
    assert!(none.ends_with("none.spread.csv"));
    assert_eq!(read_spread(&s, &none).expect("no file"), None);
    // A path through a file cannot be opened, and a directory cannot be read.
    for path in [file("through", "").join("x"), PathBuf::from(env!("CARGO_TARGET_TMPDIR"))] {
        assert!(matches!(read_spread(&s, &path), Err(RecordError::File { .. })));
    }
    let (epochs, spread) = spread(&s, 2);
    let failed = write_spread_csv(Broken, &s, 2, &epochs, &spread);
    assert!(matches!(failed, Err(TrajectoryError::Io(e)) if e.to_string() == "full"));
}
