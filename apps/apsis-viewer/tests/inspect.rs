//! What there is to read of a run's objects, against its scenario.

mod common;

use apsis_viewer::inspect::{Section, Value, inspect};
use apsis_viewer::objects::{Object, Objects, Part};
use apsis_viewer::quantity::Quantity;
use common::equipped;
use hifitime::Unit;

/// The number of the field `name`, SI.
fn number(sections: &[Section], name: &str) -> f64 {
    let mut fields = sections.iter().flat_map(|s| &s.fields);
    match fields.find(|f| f.name == name).map(|f| &f.value) {
        Some(Value::Number(x, _)) => *x,
        other => panic!("{name}: {other:?}"),
    }
}

/// The words of the field `name`.
fn words(sections: &[Section], name: &str) -> String {
    let field = sections.iter().flat_map(|s| &s.fields).find(|f| f.name == name);
    field.unwrap_or_else(|| panic!("no {name}")).value.shown().0
}

#[test]
fn a_spacecraft_reads_as_its_scenario_has_it() {
    let run = equipped("inspect_craft");
    let start = run.span().0;
    let chaser = inspect(&run, Object::Craft(1), start, &run.at(start));
    for (name, value, tolerance) in [
        ("semi-major axis", 6.878e6, 1e-3),
        ("eccentricity", 0.0, 1e-9),
        ("inclination", 51.6_f64.to_radians(), 1e-9),
        ("RAAN", 30_f64.to_radians(), 1e-9),
        ("mass", 500.0, 0.0),
        // Over the Earth's equatorial radius in the kernels.
        ("altitude", 6.878e6 - 6_378_136.6, 1e-3),
        // The circular speed.
        ("speed", (3.986_004_418e14_f64 / 6.878e6).sqrt(), 1e-6),
    ] {
        let read = number(&chaser, name);
        assert!((read - value).abs() <= tolerance, "{name}: {read}");
    }
    assert_eq!(words(&chaser, "position 1-sigma"), "not computed: the files hold no covariance");
    assert_eq!(words(&chaser, "keepout"), "violated 1 times in this run");
    assert_eq!(words(&chaser, "forces"), "point mass");
    assert!(words(&chaser, "next").starts_with("T+0d 01:00:00.000 maneuver, 2.000 m/s RTN (flown"));
}

#[test]
fn a_range_is_the_chord_between_two_and_its_limit_is_the_constraints() {
    let run = equipped("inspect_range");
    let curve = Quantity::Range(0).curve(&run, 1).expect("two spacecraft");
    // A quarter of a degree of one circle, km.
    let chord = 2.0 * 6878.0 * 0.125_f64.to_radians().sin();
    assert!((curve.y[0] - chord).abs() < 1e-6, "{}", curve.y[0]);
    assert_eq!((curve.x.len(), curve.x[360]), (361, 21_600.0));
    assert_eq!(Quantity::Range(0).limits(&run, 1), [("keepout", 25_000.0, f64::INFINITY)]);
    for (quantity, why) in [
        (Quantity::Range(1), "chaser is the spacecraft itself"),
        (Quantity::Range(7), "no such spacecraft in this run"),
        (Quantity::Energy, "chaser has no battery"),
    ] {
        assert_ne!(quantity.name(&run), "");
        let absent = quantity.curve(&run, 1).err().expect("absent");
        assert_eq!(absent, format!("not computed: {why}"));
    }
}

#[test]
fn stations_and_parts_read_as_configured_and_at_the_epoch() {
    let run = equipped("inspect_parts");
    let read = |object, at: f64| {
        let at = run.span().0 + at * Unit::Second;
        inspect(&run, object, at, &run.at(at))
    };
    let turin = read(Object::Station(0), 2500.0);
    assert_eq!((number(&turin, "latitude"), number(&turin, "height")), (0.8, 300.0));
    assert_eq!(words(&turin, "leo"), "in view");
    assert!(words(&read(Object::Station(0), 3500.0), "leo").starts_with("not in view; "));

    let battery = read(Object::Part(0, Part::Battery), 60.0);
    assert_eq!(
        (number(&battery, "battery level"), number(&battery, "capacity")),
        (539_990.0, 540_000.0)
    );
    assert_eq!(words(&battery, "charging power"), "not computed: the files hold only levels");
    let modes = read(Object::Part(0, Part::Modes), 0.0);
    assert_eq!(words(&modes, "mode"), "nominal");
    assert_eq!(words(&modes, "mode safe"), "100 W load, 0 kbit/s, no thrust, downlink");
    assert_eq!(words(&modes, "rule low"), "battery under 45.000 Wh: to mode safe");
    // The seventh crossing, at 4200 s, is the rule's.
    assert_eq!(words(&read(Object::Craft(0), 4199.0), "mode"), "nominal");
    assert_eq!(words(&read(Object::Craft(0), 4200.0), "mode"), "safe");

    // No object is empty, and no field is without a value.
    for row in &Objects::new(&run).rows {
        let sections = read(row.object, 100.0);
        assert!(!sections.is_empty(), "{}", row.name);
        for field in sections.iter().flat_map(|s| &s.fields) {
            let shown = field.value.shown().0;
            assert!(!shown.is_empty() && !shown.contains("NaN"), "{}: {field:?}", row.name);
        }
    }
}
