//! Round trips of the `apsis.v1` messages (ADR 0046).
use apsis_net::proto::{
    Estimate, Failure, Frame, Input, Margin, Outcome, Plan, Prediction, Range, State, Violation,
    failure::Part, input, outcome,
};
use prost::Message;

fn round_trip<M: Message + Default>(m: &M) -> M {
    M::decode(m.encode_to_vec().as_slice()).expect("decodes")
}

fn state() -> State {
    State {
        epoch: -7,
        frame: Some(Frame { centre: 399, orientation: 1 }),
        r: vec![7.0e6, -0.0, 1.5],
        v: vec![0.0, 7.5e3, f64::MIN_POSITIVE / 2.0],
    }
}

fn estimate() -> Estimate {
    Estimate { spacecraft: 3, state: Some(state()), covariance: vec![1.0; 21] }
}

#[test]
fn input_with_estimate_round_trips() {
    let m = Input { input: Some(input::Input::Estimate(estimate())) };
    assert_eq!(round_trip(&m), m);
}

#[test]
fn outcome_round_trips() {
    for o in [outcome::Outcome::Plan(vec![9; 32]), outcome::Outcome::Refused("late".into())] {
        let m = Outcome { outcome: Some(o) };
        assert_eq!(round_trip(&m), m);
    }
}

#[test]
fn plan_round_trips() {
    let m = Plan { digest: vec![1; 32], spacecraft: vec![estimate()], ..Plan::default() };
    assert_eq!(round_trip(&m), m);
}

fn prediction() -> Prediction {
    Prediction {
        plan: vec![1; 32],
        fork: Some(0),
        until: None,
        stop: String::new(),
        samples: vec![estimate()],
        events: vec![],
        violations: vec![],
        least: vec![],
        ..Prediction::default()
    }
}

#[test]
fn prediction_round_trips() {
    let m = prediction();
    assert_eq!(round_trip(&m), m);
}

#[test]
fn prediction_with_violations_and_margins_round_trips() {
    let open = Violation { constraint: 0, start: None, end: Some(0), worst: -2.5, worst_epoch: -7 };
    let closed = Violation { constraint: 1, start: Some(3), end: Some(9), ..open };
    let least = vec![Margin { value: Some(0.0), epoch: Some(0) }, Margin::default()];
    let m = Prediction { violations: vec![open, closed], least, ..prediction() };
    assert_eq!(round_trip(&m), m);
}

#[test]
fn a_prediction_without_constraints_keeps_its_bytes() {
    // The wire format of fields 1, 2 and 5, the only ones this input sets.
    let want = [
        &[0x0a, 32][..],
        &[1; 32],
        &[0x11, 0, 0, 0, 0, 0, 0, 0, 0, 0x2a],
        &estimate().encode_length_delimited_to_vec(),
    ];
    assert_eq!(prediction().encode_to_vec(), want.concat());
}

#[test]
fn an_older_message_without_the_new_fields_still_decodes() {
    // A `Plan` of fields 1 and 2, and a `Prediction` of fields 1, 2 and 5: what the schema held before.
    let digest = [&[0x0a, 32][..], &[1; 32]].concat();
    let sample = estimate().encode_length_delimited_to_vec();
    let plan = [&digest[..], &[0x12], &sample].concat();
    let want = Plan { digest: vec![1; 32], spacecraft: vec![estimate()], ..Plan::default() };
    assert_eq!(Plan::decode(plan.as_slice()), Ok(want));
    let old = [&digest[..], &[0x11, 0, 0, 0, 0, 0, 0, 0, 0, 0x2a], &sample].concat();
    assert_eq!(Prediction::decode(old.as_slice()), Ok(prediction()));
}

#[test]
fn wheel_and_couple_failures_round_trip() {
    for part in [Part::Wheel(0), Part::Wheel(255), Part::Couple(0), Part::Couple(255)] {
        let m = Failure { epoch: -7, part: Some(part) };
        assert_eq!(round_trip(&m), m);
    }
}

#[test]
fn the_earlier_failures_keep_their_bytes() {
    let one = 1.0f64.to_le_bytes();
    for (part, want) in [
        (Part::Array(1.0), [&[0x11][..], &one].concat()),
        (Part::Battery(1.0), [&[0x19][..], &one].concat()),
        (Part::Transmitter(true), vec![0x20, 1]),
        (Part::Thruster(true), vec![0x28, 1]),
    ] {
        assert_eq!(Failure { epoch: 0, part: Some(part) }.encode_to_vec(), want);
    }
}

#[test]
fn state_doubles_round_trip_in_bits() {
    let nan = f64::from_bits(0x7ff8_0000_dead_beef);
    let m = State { r: vec![-0.0, nan, 1.0], v: vec![f64::INFINITY, 5e-324, -0.0], ..state() };
    let back = round_trip(&m);
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&back.r), bits(&m.r));
    assert_eq!(bits(&back.v), bits(&m.v));
}

#[test]
fn optional_double_keeps_negative_zero_distinct_from_absent() {
    let range = |x| Range { station: vec![], range: x };
    let zero = round_trip(&range(Some(-0.0)));
    assert_eq!(zero.range.map(f64::to_bits), Some((-0.0f64).to_bits()));
    assert_eq!(round_trip(&range(None)).range, None);
}
