//! The violations and margins files of ADR 0054: hand-written text for a hand-made list.

use apsis_core::subsystem::Quantity;
use apsis_io::scenario::{ConstraintKind, ConstraintTerm};
use apsis_io::trajectory::{read_violations_csv, write_constraints_csv};
use apsis_sim::{constraint::Level, constraint::Violation, optimise::Element, world::SpacecraftId};
use hifitime::{Duration, Epoch};

const VIOLATIONS: &str = "# apsis-violations 1\n\
    constraint,spacecraft,start_et_ns,end_et_ns,worst,worst_et_ns\n\
    floor,leo,,5000000000,-12.5,2000000000\n\
    tilt,chaser,10000000000,20000000000,-0.001,15000000000\n\
    silence,chaser,30000000000,,-1e-7,40000000000\n";
const MARGINS: &str = "# apsis-margins 1\n\
    constraint,spacecraft,unit,least,least_et_ns,violations\n\
    floor,leo,m,-12.5,2000000000,1\n\
    shape,leo,1,0.25,7000000000,0\n\
    tilt,chaser,rad,-0.001,15000000000,1\n\
    dod,leo,J,100.0,1000000000,0\n\
    mem,chaser,bit,,,0\n\
    heat,chaser,K,280.5,3000000000,0\n\
    silence,chaser,s,-1e-7,40000000000,1\n";

fn at(s: f64) -> Epoch {
    Epoch::from_et_duration(Duration::from_seconds(s))
}

fn band(level: Level) -> ConstraintKind {
    ConstraintKind::Band(level, 0.0, 1.0)
}

fn terms() -> Vec<ConstraintTerm> {
    let kinds = [
        ("floor", 0, band(Level::Altitude(6.378e6))),
        ("shape", 0, band(Level::Element(Element::Eccentricity, 4e14))),
        ("tilt", 1, band(Level::Element(Element::Inclination, 4e14))),
        ("dod", 0, band(Level::Subsystem(Quantity::Energy))),
        ("mem", 1, band(Level::Subsystem(Quantity::Data))),
        ("heat", 1, band(Level::Subsystem(Quantity::Temperature))),
        ("silence", 1, ConstraintKind::LongestGap(vec![], 3.0)),
    ];
    kinds
        .into_iter()
        .map(|(n, sc, kind)| ConstraintTerm { name: n.into(), spacecraft: SpacecraftId(sc), kind })
        .collect()
}

fn violations() -> Vec<Violation> {
    let v = |constraint, start: Option<f64>, end: Option<f64>, worst, t| {
        let (start, end) = (start.map(at), end.map(at));
        Violation { constraint, start, end, worst, at: at(t) }
    };
    vec![
        v(0, None, Some(5.0), -12.5, 2.0),
        v(2, Some(10.0), Some(20.0), -0.001, 15.0),
        v(6, Some(30.0), None, -1e-7, 40.0),
    ]
}

fn written() -> (String, String) {
    let least = [
        Some((-12.5, at(2.0))),
        Some((0.25, at(7.0))),
        Some((-0.001, at(15.0))),
        Some((100.0, at(1.0))),
        None,
        Some((280.5, at(3.0))),
        Some((-1e-7, at(40.0))),
    ];
    let names = ["leo", "chaser"].map(String::from);
    let (mut v, mut m) = (vec![], vec![]);
    write_constraints_csv(&mut v, &mut m, &names, &terms(), &violations(), &least).expect("write");
    (String::from_utf8(v).expect("UTF-8"), String::from_utf8(m).expect("UTF-8"))
}

#[test]
fn the_files_match_the_text_for_open_ends_a_missing_least_and_each_unit() {
    assert_eq!(written(), (VIOLATIONS.to_owned(), MARGINS.to_owned()));
}

#[test]
fn the_violations_file_reads_back_with_its_open_start_and_end() {
    let read = read_violations_csv(VIOLATIONS.as_bytes(), &terms()).expect("read");
    assert_eq!(read, violations());
}

#[test]
fn the_reader_refuses_a_wrong_tag_a_wrong_version_and_an_unknown_name() {
    let columns = "constraint,spacecraft,start_et_ns,end_et_ns,worst,worst_et_ns\n";
    let cases = [
        ("# apsis-events 1\n", "", "NotTrajectory"),
        ("# apsis-violations 2\n", columns, "NotTrajectory"),
        (
            "# apsis-violations 1\n",
            &format!("{columns}ghost,leo,,5,-1.0,2\n"),
            "UnknownName(\"ghost\")",
        ),
    ];
    for (head, rest, want) in cases {
        let got = read_violations_csv(format!("{head}{rest}").as_bytes(), &terms());
        assert_eq!(format!("{:?}", got.expect_err("refused")), want, "{head}");
    }
}

#[test]
fn the_writer_refuses_an_out_of_range_constraint_and_a_short_margin_list() {
    let names = ["leo", "chaser"].map(String::from);
    let out_of_range = [Violation { constraint: 99, ..violations()[0] }];
    let none = vec![None; terms().len()];
    let cases = [
        (&out_of_range[..], &none[..], "UnknownName(\"99\")"),
        (&[][..], &none[1..], "MarginsLength(6, 7)"),
    ];
    for (v, least, want) in cases {
        let got = write_constraints_csv(vec![], vec![], &names, &terms(), v, least);
        assert_eq!(format!("{:?}", got.expect_err("refused")), want);
    }
}
