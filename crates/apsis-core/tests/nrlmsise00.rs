//! NRLMSISE-00 atmosphere (ADR 0029): the pinned crate against the 17 published cases of Brodowski's C, and
//! `Nrlmsise00` against Orekit's `NRLMSISE00` (data from `data/nrlmsise00_reference.py`). Tests that need the pinned
//! space-weather file are ignored without the dataset.

use approx::assert_relative_eq;
use apsis_core::atmosphere::{Activity, Atmosphere, Nrlmsise00, Weather};
use apsis_core::frame::Geodetic;
use apsis_core::space_weather::SpaceWeather;
use apsis_core::time::parse_utc;
use hifitime::{Epoch, TimeUnits};
use nalgebra::Vector3;
use nrlmsise00::{Input, MagneticActivity, Model, Switches};
use std::{collections::HashMap, env, fs::File, io::BufReader, sync::Arc, thread};

const PUBLISHED: &str = include_str!("data/nrlmsise00_published.csv");
const POINTS: &str = include_str!("data/nrlmsise00_points.csv");
const RECORD: &str = include_str!("data/nrlmsise00_record.csv");
/// Constant activity against Orekit: the fixture's positions are Orekit's ITRF, ours ITRF93, and the header measures
/// the density difference between them at 2.1e-8 relative at most; twice that is 4.2e-8, inside ADR 0029's 5e-8.
/// Apparent solar time (3.2e-3), geocentric latitude (about 1e-3) and g/cm^3 (a factor 1e3) are far outside.
const POINTS_TOL: f64 = 4.2e-8;
/// With the record: the header measures 3.1e-8 at most, twice that exceeds ADR 0029's 5e-8, which is the bound.
const RECORD_TOL: f64 = 5e-8;

/// The data rows of a fixture as maps from the column names of its header line.
fn table(text: &str) -> Vec<HashMap<&str, &str>> {
    let mut lines = text.lines().filter(|l| !l.starts_with('#'));
    let names: Vec<&str> = lines.next().expect("header").split(',').collect();
    lines.map(|l| names.iter().copied().zip(l.split(',')).collect()).collect()
}

fn number(row: &HashMap<&str, &str>, name: &str) -> f64 {
    row[name].parse().unwrap_or_else(|_| panic!("{name} of {row:?}"))
}

fn utc(label: &str) -> Epoch {
    parse_utc(&format!("{label}Z")).expect("UTC label")
}

/// C's `%E` with 6 digits, as the published file prints: `4.074714E-15`, `0.000000E+00`.
fn printf_e(x: f64) -> String {
    let text = format!("{x:.6E}");
    let (mantissa, exponent) = text.split_once('E').expect("exponent");
    let exponent: i32 = exponent.parse().expect("integer exponent");
    format!("{mantissa}E{}{:02}", if exponent < 0 { '-' } else { '+' }, exponent.abs())
}

fn pinned() -> Arc<SpaceWeather> {
    let path =
        env::var("APSIS_DATASET_SPACE_WEATHER").expect("dataset unset: run through the gate");
    let file = File::open(path).expect("opens");
    Arc::new(SpaceWeather::read_cssi(BufReader::new(file)).expect("pinned file reads"))
}

#[test]
fn published_cases_print_as_the_published_strings() {
    // Switches::reference is CGS with every switch 1, as nrlmsise-00_test.c; the output is compared as text, as the
    // published file's 7 digits: any change of the pinned crate's arithmetic that shows in them fails.
    let model = Model::with_switches(Switches::reference());
    let rows = table(PUBLISHED);
    assert_eq!(rows.len(), 17);
    for row in rows {
        let n = |name: &str| number(&row, name);
        let magnetic = if row["sw9"] == "-1" {
            MagneticActivity::History { ap: [0, 1, 2, 3, 4, 5, 6].map(|i| n(&format!("ap_a{i}"))) }
        } else {
            MagneticActivity::Daily { ap: n("ap") }
        };
        let input = Input {
            day_of_year: row["doy"].parse().expect("day of year"),
            seconds_of_day: n("sec"),
            altitude_km: n("alt"),
            latitude_deg: n("lat"),
            longitude_deg: n("lon"),
            local_solar_time_h: n("lst"),
            f107_average: n("f107a"),
            f107: n("f107"),
            magnetic,
        };
        let o = model.gtd7(&input);
        let got = [
            o.helium,
            o.atomic_oxygen,
            o.molecular_nitrogen,
            o.molecular_oxygen,
            o.argon,
            o.total_mass,
            o.hydrogen,
            o.atomic_nitrogen,
            o.anomalous_oxygen,
        ];
        for (i, value) in got.into_iter().enumerate() {
            assert_eq!(printf_e(value), row[format!("d{i}").as_str()], "case {} d{i}", row["case"]);
        }
        for (name, value) in [("t0", o.exospheric_temperature), ("t1", o.temperature)] {
            assert_eq!(printf_e(value), row[name], "case {} {name}", row["case"]);
        }
    }
}

#[test]
fn constant_activity_density_matches_orekit_at_every_point() {
    // Orekit with switch 9 = 1 and the same F10.7, mean and Ap at every point: ADR 0029 says 1e-13 in ITRF, the rest
    // is the ITRF to ITRF93 difference of the positions (POINTS_TOL).
    let rows = table(POINTS);
    assert_eq!(rows.len(), 28);
    for row in rows {
        let activity = Activity {
            f107: number(&row, "f107"),
            f107_average: number(&row, "f107_average"),
            ap: number(&row, "ap"),
        };
        let position = Vector3::new(number(&row, "x_m"), number(&row, "y_m"), number(&row, "z_m"));
        let got = Nrlmsise00::new(Weather::Constant(activity)).density(&position, utc(row["utc"]));
        assert_relative_eq!(got, number(&row, "density_kg_m3"), max_relative = POINTS_TOL);
    }
}

#[test]
#[ignore = "dataset: space_weather"]
fn record_density_matches_orekit_at_every_point() {
    // Orekit with the file's previous-day F10.7, centred mean and ap history: a day's own F10.7, or the daily Ap,
    // changes these storm and slot-boundary rows by far more than RECORD_TOL.
    let model = Nrlmsise00::new(Weather::Record(pinned()));
    let rows = table(RECORD);
    assert_eq!(rows.len(), 16);
    for row in rows {
        let position = Vector3::new(number(&row, "x_m"), number(&row, "y_m"), number(&row, "z_m"));
        let got = model.density(&position, utc(row["utc"]));
        assert_relative_eq!(got, number(&row, "density_kg_m3"), max_relative = RECORD_TOL);
    }
}

/// A CSSI file of 100 days from 2001-01-01 (the layout of `tests/space_weather.rs`): the 3-hourly ap of slot `k`
/// counted from the first day is `ap(k)`, the daily Ap 4, F10.7 observed 150 and its centred mean 140.
fn weather(ap: impl Fn(i64) -> i64) -> Arc<SpaceWeather> {
    let start = Epoch::from_gregorian_utc_at_midnight(2001, 1, 1);
    let rows: Vec<String> = (0..100_i64)
        .map(|i| {
            let (year, month, day, ..) = (start + i.days()).to_gregorian_utc();
            let slots: Vec<String> = (0..8).map(|k| ap(8 * i + k).to_string()).collect();
            let kp = ["30"; 8].join(" ");
            let tail = "1.1 5 80 500.0 0 600.0 700.0 150.0 140.0 300.0";
            format!("{year} {month} {day} 1700 19 {kp} 240 {} 4 {tail}", slots.join(" "))
        })
        .collect();
    let text = format!(
        "DATATYPE CssiSpaceWeather\nVERSION 1.2\nNUM_OBSERVED_POINTS 100\nBEGIN OBSERVED\n{}\nEND OBSERVED\n",
        rows.join("\n")
    );
    Arc::new(SpaceWeather::read_cssi(text.as_bytes()).expect("test file reads"))
}

fn quiet() -> Arc<SpaceWeather> {
    weather(|_| 4)
}

fn point() -> Vector3<f64> {
    Geodetic { latitude: 30f64.to_radians(), longitude: 40f64.to_radians(), height: 400e3 }.itrf93()
}

const ACTIVITY: Activity = Activity { f107: 150.0, f107_average: 140.0, ap: 15.0 };

#[test]
fn record_density_is_nan_before_the_span_and_at_its_end_and_finite_just_inside() {
    let record = quiet();
    let (start, end) = record.span();
    let model = Nrlmsise00::new(Weather::Record(record));
    let one = 1.seconds();
    for (epoch, finite) in [(start - one, false), (start, true), (end - one, true), (end, false)] {
        let rho = model.density(&point(), epoch);
        assert!(if finite { rho > 0.0 && rho.is_finite() } else { rho.is_nan() }, "{epoch}: {rho}");
    }
}

#[test]
fn constant_density_is_finite_outside_any_record() {
    let model = Nrlmsise00::new(Weather::Constant(ACTIVITY));
    for label in ["1960-03-01T12:00:00", "2100-03-01T12:00:00"] {
        let rho = model.density(&point(), utc(label));
        assert!(rho.is_finite() && rho > 0.0, "{label}: {rho}");
    }
}

#[test]
fn density_is_bit_identical_on_a_second_call_and_from_a_second_model() {
    let epoch = utc("2001-02-20T09:00:00");
    for weather in [Weather::Constant(ACTIVITY), Weather::Record(quiet())] {
        let (a, b) = (Nrlmsise00::new(weather.clone()), Nrlmsise00::new(weather));
        let first = a.density(&point(), epoch);
        assert!(first.is_finite());
        assert_eq!(a.density(&point(), epoch).to_bits(), first.to_bits());
        assert_eq!(b.density(&point(), epoch).to_bits(), first.to_bits());
    }
}

#[test]
fn record_density_steps_with_the_ap_history_at_a_slot_boundary() {
    // Slots from 403 (day 50, 09:00 UTC) have ap 200, the others 4; the daily Ap is 4 throughout. Across 09:00 of
    // day 50 only the history changes. Across 09:00 of day 45 nothing but time does: a diurnal swing of ln(rho) of amplitude A
    // changes it by A 2 pi 2 / 86400 = 1.5e-4 A over 2 s, so 1e-3 bounds the quiet change for A up to 7, and ten
    // times it with 1e-2 (an ap of 200 in the epoch's slot raises the density by tens of percent) marks the history. A daily Ap or a single ap throughout would give the same on both days.
    let model = Nrlmsise00::new(Weather::Record(weather(|k| if k >= 403 { 200 } else { 4 })));
    let across = |label: &str| {
        let boundary = utc(label);
        let one = 1.seconds();
        let (before, after) =
            (model.density(&point(), boundary - one), model.density(&point(), boundary + one));
        ((after - before) / before).abs()
    };
    let (storm, calm) = (across("2001-02-20T09:00:00"), across("2001-02-15T09:00:00"));
    assert!(calm < 1e-3, "calm {calm}");
    assert!(storm > 10.0 * calm && storm > 1e-2, "storm {storm}, calm {calm}");
}

#[test]
fn density_at_400_km_grows_with_the_flux() {
    let epoch = utc("2024-06-20T12:00:00");
    let at = |flux: f64| {
        Nrlmsise00::new(Weather::Constant(Activity { f107: flux, f107_average: flux, ap: 4.0 }))
            .density(&point(), epoch)
    };
    assert!(at(200.0) > at(80.0), "{} {}", at(200.0), at(80.0));
}

#[test]
fn nrlmsise00_is_send_sync_and_an_atmosphere_behind_an_arc() {
    fn send_sync<T: Send + Sync>() {}
    send_sync::<Nrlmsise00>();
    let epoch = utc("2024-06-20T12:00:00");
    let direct = Nrlmsise00::new(Weather::Constant(ACTIVITY)).density(&point(), epoch);
    let shared: Arc<dyn Atmosphere> = Arc::new(Nrlmsise00::new(Weather::Constant(ACTIVITY)));
    let from_thread = {
        let shared = Arc::clone(&shared);
        thread::spawn(move || shared.density(&point(), epoch)).join().expect("thread")
    };
    assert!(direct.is_finite());
    assert_eq!(from_thread.to_bits(), direct.to_bits());
}
