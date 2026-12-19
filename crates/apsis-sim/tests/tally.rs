//! `Tally` against ADR 0054, "Amendment: the tally", items 3 to 6. Hand-made pieces, exact values.

use apsis_core::propagator::Piece;
use apsis_sim::constraint::{Fold, Tally, Violation};
use hifitime::{Duration, Epoch};

type P = (f64, f64, f64, f64); // from, to, at, value
type Call<'a> = (f64, bool, &'a [P]); // segment epoch, negative, pieces
const MET: P = (0.0, 5.0, 0.0, 1.0); // met, E(0) to E(5)
const NEG: P = (5.0, 10.0, 7.0, -2.0); // negative, E(5) to E(10), least -2 at E(7)
const MET2: P = (10.0, 20.0, 10.0, 3.0);
const LEVEL: Fold = Fold::Level;
const LONG: Fold = Fold::Longest(10.0);
const LONGRUN: [P; 3] = [MET, (5.0, 30.0, 20.0, -4.0), (30.0, 40.0, 30.0, 1.0)]; // 25 s run

fn day(l: f64) -> Fold {
    Fold::Daily(l, e(0.0))
}

fn e(t: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + Duration::from_seconds(t)
}

fn v(start: Option<f64>, end: Option<f64>, worst: f64, at: f64) -> Violation {
    Violation { constraint: 0, start: start.map(e), end: end.map(e), worst, at: e(at) }
}

fn pieces(ps: &[P]) -> Vec<Piece> {
    ps.iter().map(|&(from, to, at, value)| Piece { from, to, at, value }).collect()
}

/// A tally after `calls` at place `c` and the violations they fold.
fn play(f: Fold, c: usize, calls: &[Call]) -> (Tally, Vec<Violation>) {
    let mut t = Tally::default();
    let folds = calls.iter().flat_map(|&(s, n, ps)| t.fold(f, c, e(s), n, &pieces(ps))).collect();
    (t, folds)
}

fn run1(f: Fold, negative: bool, ps: &[P]) -> Vec<Violation> {
    play(f, 0, &[(0.0, negative, ps)]).1
}

fn least(f: Fold, calls: &[Call]) -> Option<(f64, Epoch)> {
    play(f, 0, calls).0.least()
}

#[test]
fn level_run_starts_and_ends_at_piece_edges_within_a_call_and_across_two() {
    // Start E(5) of the first negative piece, end E(from) of the next met piece, worst its least value at E(at).
    assert_eq!(run1(LEVEL, false, &[MET, NEG, MET2]), [v(Some(5.0), Some(10.0), -2.0, 7.0)]);
    // Call 2 at E(10) reads 0..10 as E(10)..E(20): the run is E(5) to E(20), worst -5 at E(15).
    let calls: [Call; 2] =
        [(0.0, false, &[MET, NEG]), (10.0, true, &[(0.0, 10.0, 5.0, -5.0), MET2])];
    assert_eq!(play(LEVEL, 0, &calls).1, [v(Some(5.0), Some(20.0), -5.0, 15.0)]);
}

#[test]
fn level_sign_comes_from_negative_never_from_value() {
    // A met piece of -1e-12 opens nothing. A negative piece of +1e-12 or 0 at E(2) is in its run to E(10), worst -3 at E(8).
    assert_eq!(run1(LEVEL, false, &[(0.0, 5.0, 0.0, -1e-12)]), []);
    for value in [1e-12, 0.0] {
        let calls: [Call; 2] = [
            (0.0, false, &[(0.0, 2.0, 0.0, 1.0), (2.0, 5.0, 2.0, value)]),
            (0.0, true, &[(5.0, 10.0, 8.0, -3.0), MET2]),
        ];
        assert_eq!(play(LEVEL, 0, &calls).1, [v(Some(2.0), Some(10.0), -3.0, 8.0)]);
    }
}

#[test]
fn level_run_whose_worst_is_not_below_zero_is_not_emitted() {
    // The only negative piece reads +1e-12 or 0: worst is not below 0.
    for value in [1e-12, 0.0] {
        assert_eq!(run1(LEVEL, false, &[MET, (5.0, 10.0, 5.0, value), MET2]), []);
    }
}

#[test]
fn level_piece_with_equal_ends_is_skipped_and_does_not_flip_the_sign() {
    // The empty piece (value -9) is ignored: met, skipped, negative, met is E(5) to E(10), worst -2 at E(7); its -9 never enters `least`, -2 at E(7).
    let ps = [MET, (5.0, 5.0, 5.0, -9.0), NEG, MET2];
    assert_eq!(run1(LEVEL, false, &ps), [v(Some(5.0), Some(10.0), -2.0, 7.0)]);
    assert_eq!(least(LEVEL, &[(0.0, false, &ps)]), Some((-2.0, e(7.0))));
}

#[test]
fn level_run_open_at_the_first_epoch_has_no_start_and_one_open_at_close_no_end() {
    // First epoch: start None, end E(10). Open at close: from E(5), end None, returned by `close` and not by `fold`.
    assert_eq!(run1(LEVEL, true, &[NEG, MET2]), [v(None, Some(10.0), -2.0, 7.0)]);
    let (mut t, folds) = play(LEVEL, 0, &[(0.0, false, &[MET, NEG])]);
    assert_eq!((folds, t.close(LEVEL, 0, e(30.0))), (vec![], Some(v(Some(5.0), None, -2.0, 7.0))));
}

#[test]
fn level_ties_keep_the_first_in_worst_and_least() {
    // Pieces at E(1) and E(2.5) both read -2: the run's worst and `least` are at E(1).
    let calls: [Call; 2] = [
        (0.0, false, &[(0.0, 1.0, 0.0, 1.0), (1.0, 2.0, 1.0, -2.0)]),
        (0.0, true, &[(2.0, 3.0, 2.5, -2.0), (3.0, 4.0, 3.0, 1.0)]),
    ];
    assert_eq!(play(LEVEL, 0, &calls).1, [v(Some(1.0), Some(3.0), -2.0, 1.0)]);
    assert_eq!(least(LEVEL, &calls), Some((-2.0, e(1.0))));
}

#[test]
fn level_least_is_over_all_pieces_met_ones_included() {
    // Met values 1 at E(0) then 0.5 at E(7): least 0.5 at E(7).
    let calls: [Call; 2] = [(0.0, false, &[MET]), (0.0, false, &[(5.0, 10.0, 7.0, 0.5)])];
    assert_eq!(least(LEVEL, &calls), Some((0.5, e(7.0))));
}

#[test]
fn level_least_is_none_before_a_piece_and_when_every_value_is_nan() {
    assert_eq!(Tally::default().least(), None);
    assert_eq!(least(LEVEL, &[(0.0, false, &[(0.0, 5.0, 1.0, f64::NAN)])]), None);
}

#[test]
fn level_epochs_are_floored_to_the_nanosecond() {
    // A `from` of 5 s + 0.9 ns is E(5 s): the start is not rounded up to 5 s + 1 ns.
    let ps = [(0.0, 5.0000000009, 0.0, 1.0), (5.0000000009, 10.0, 7.0, -2.0), MET2];
    assert_eq!(run1(LEVEL, false, &ps), [v(Some(5.0), Some(10.0), -2.0, 7.0)]);
}

#[test]
fn close_gives_none_when_the_run_closed_earlier() {
    for (f, ps) in [(LEVEL, [MET, NEG, MET2]), (LONG, LONGRUN)] {
        let (mut t, folds) = play(f, 0, &[(0.0, false, &ps)]);
        assert_eq!(folds.len(), 1);
        assert_eq!(t.close(f, 0, e(50.0)), None);
    }
}

#[test]
fn longest_run_over_the_limit_violates_from_start_plus_limit_exact_or_shorter_does_not() {
    // Run E(5) to E(30) is 25 s > 10: from E(15) to E(30), worst 10 - 25 = -15 at E(30). Of 10 s or 3 s: none.
    assert_eq!(run1(LONG, false, &LONGRUN), [v(Some(15.0), Some(30.0), -15.0, 30.0)]);
    for to in [15.0, 8.0] {
        assert_eq!(run1(LONG, false, &[MET, (5.0, to, 6.0, -4.0), (to, 40.0, to, 1.0)]), []);
    }
}

#[test]
fn longest_run_open_at_the_first_epoch_counts_from_there_and_one_open_at_close_ends_at_it() {
    // E(0) to E(30) is 30 s: start None, end E(30), worst 10 - 30 = -20. E(5) to close's E(40) is 35 s: from E(15), end None.
    let ps = [(0.0, 30.0, 5.0, -1.0), (30.0, 40.0, 30.0, 1.0)];
    assert_eq!(run1(LONG, true, &ps), [v(None, Some(30.0), -20.0, 30.0)]);
    let (mut t, folds) = play(LONG, 0, &[(0.0, false, &[MET, (5.0, 12.0, 8.0, -4.0)])]);
    let want = (vec![], Some(v(Some(15.0), None, -25.0, 40.0)));
    assert_eq!((folds, t.close(LONG, 0, e(40.0))), want);
    assert_eq!(t.least(), Some((-25.0, e(40.0))));
}

#[test]
fn longest_least_is_the_least_limit_minus_length_over_ended_runs() {
    // Runs of 25 s (-15, ended E(30)) and 4 s (+6, ended E(39)): -15 at E(30). The open run is not counted before `close`.
    let ps = [
        (5.0, 30.0, 20.0, -4.0),
        (30.0, 35.0, 30.0, 1.0),
        (35.0, 39.0, 36.0, -1.0),
        (39.0, 49.0, 40.0, 1.0),
    ];
    assert_eq!(least(LONG, &[(0.0, true, &ps)]), Some((-15.0, e(30.0))));
    assert_eq!(least(LONG, &[(0.0, false, &[MET, (5.0, 12.0, 8.0, -4.0)])]), None);
}

const DAY1: [P; 3] = [(0.0, 1e2, 0.0, 1.0), (1e2, 8e4, 5e3, -1.0), (8e4, 9e4, 8.5e4, 1.0)];

#[test]
fn daily_window_under_the_limit_violates_with_its_edges_and_exactly_the_limit_does_not() {
    // Met 100 s, negative to 80000 s, met to 90000 s, split at E(86400): W0 = 100 + 6400 = 6500 s < 7000, worst -500 at its end (unsplit 10100 s passes); W1 is not reached, and `close` judges no partial window.
    let (mut t, folds) = play(day(7000.0), 0, &[(0.0, false, &DAY1)]);
    let want = (vec![v(Some(0.0), Some(86400.0), -500.0, 86400.0)], None);
    assert_eq!((folds, t.close(day(7000.0), 0, e(1e5))), want);
    assert_eq!(run1(day(6500.0), false, &DAY1), []);
}

#[test]
fn daily_window_starting_before_the_first_epoch_is_never_judged() {
    // First epoch E(100) is inside W0: W0 (100 s met) is skipped; W1 has no contact: 0 - 7000 at E(172800).
    let ps = [(100.0, 200.0, 100.0, 1.0), (200.0, 172900.0, 5000.0, -1.0)];
    assert_eq!(
        run1(day(7000.0), false, &ps),
        [v(Some(86400.0), Some(172800.0), -7000.0, 172800.0)]
    );
}

#[test]
fn daily_least_is_the_least_total_minus_limit_over_judged_windows() {
    // None before a window is judged; W0 -500; W1 (3600 + 82800 s) is +79400: the least stays -500 at E(86400).
    let d1: Call = (0.0, false, &DAY1);
    assert_eq!(least(day(7000.0), &[(0.0, false, &DAY1[..1])]), None);
    assert_eq!(least(day(7000.0), &[d1]), Some((-500.0, e(86400.0))));
    let w1: Call = (0.0, false, &[(9e4, 172800.0, 1e5, 1.0)]);
    assert_eq!(least(day(7000.0), &[d1, w1]), Some((-500.0, e(86400.0))));
}

const CALLS: [Call; 2] = [
    // Two calls, a violation open after the first, for every kind (Daily 86400: W0 holds 86375 s).
    (0.0, false, &[MET, (5.0, 12.0, 8.0, -2.0)]),
    (0.0, true, &[(12.0, 30.0, 20.0, -4.0), (30.0, 86500.0, 40.0, 1.0)]),
];

#[test]
fn violations_carry_the_constraint_place_from_fold_and_from_close() {
    for f in [LEVEL, LONG, day(86400.0)] {
        assert_eq!(play(f, 7, &CALLS).1.iter().map(|x| x.constraint).collect::<Vec<_>>(), [7]);
    }
    for f in [LEVEL, LONG] {
        let closed = play(f, 7, &CALLS[..1]).0.close(f, 7, e(30.0));
        assert_eq!(closed.map(|x| x.constraint), Some(7));
    }
}

fn rest(f: Fold, t: &mut Tally) -> (Vec<Violation>, Option<Violation>, Tally) {
    (t.fold(f, 0, e(0.0), true, &pieces(CALLS[1].2)), t.close(f, 0, e(1e5)), *t)
}

#[test]
fn a_tally_copied_between_two_calls_and_fed_the_same_rest_agrees() {
    for f in [LEVEL, LONG, day(86400.0)] {
        let mut a = play(f, 0, &CALLS[..1]).0;
        let mut b = a;
        assert_eq!(rest(f, &mut a), rest(f, &mut b));
    }
}

#[test]
fn a_tally_equals_itself_after_a_postcard_round_trip_mid_run() -> Result<(), postcard::Error> {
    for f in [LEVEL, LONG, day(86400.0)] {
        let a = play(f, 0, &CALLS[..1]).0;
        assert_eq!(postcard::from_bytes::<Tally>(&postcard::to_stdvec(&a)?)?, a);
    }
    Ok(())
}
