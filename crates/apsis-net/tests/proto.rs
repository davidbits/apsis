//! Round trips of the `apsis.v1` messages (ADR 0046).
use apsis_net::proto::{
    Estimate, Frame, Input, Outcome, Plan, Prediction, Range, State, input, outcome,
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
    let m = Plan { digest: vec![1; 32], spacecraft: vec![estimate()] };
    assert_eq!(round_trip(&m), m);
}

#[test]
fn prediction_round_trips() {
    let m = Prediction {
        plan: vec![1; 32],
        fork: Some(0),
        until: None,
        stop: String::new(),
        samples: vec![estimate()],
        events: vec![],
    };
    assert_eq!(round_trip(&m), m);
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
