//! `pieces` (ADR 0054): a margin cut at the sign changes `roots` finds, each piece's least by golden section.

use approx::assert_abs_diff_eq;
use apsis_core::propagator::{Piece, PropagationError, pieces, roots};
use std::f64::consts::PI;

/// ADR 0054's bound on the least's epoch, s: golden section stops with a bracket under it.
const AT: f64 = 1e-3;
/// ADR 0054's bound on the least's value over the true one: |g''| times this, s^2 (half of 1e-3 s, squared).
const VALUE: f64 = 1.25e-7;
/// Cut times against k pi, s: `roots` ends on adjacent f64, one ulp of 20 is 3.6e-15; sin's slope there is 1.
const CUT: f64 = 1e-12;

fn cut(t0: f64, t1: f64, max_check: f64, least: bool, g: impl Fn(f64) -> f64) -> Vec<Piece> {
    pieces(t0, t1, max_check, least, |t| Ok(g(t))).expect("g never fails")
}

#[test]
fn no_sign_change_is_one_piece_from_t0_with_g_there() {
    // t^2 + 1 > 0: one piece. Cutting anywhere, or taking the value at t1 (101), would differ.
    assert_eq!(
        cut(0.0, 10.0, 1.0, false, |t| t * t + 1.0),
        [Piece { from: 0.0, to: 10.0, at: 0.0, value: 1.0 }]
    );
}

#[test]
fn sin_is_cut_at_every_multiple_of_pi_with_alternating_signs() {
    // sin on [1, 20] changes sign at pi ... 6 pi (18.85): six cuts, seven pieces; sin(1) > 0, then -, +, ...
    let p = cut(1.0, 20.0, 0.5, false, f64::sin);
    assert_eq!(p.len(), 7);
    assert_eq!((p[0].from, p[6].to), (1.0, 20.0));
    for (k, w) in p.iter().enumerate() {
        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
        assert!(sign * w.value >= 0.0, "piece {k}: {w:?}");
        assert_eq!((w.at, w.value), (w.from, w.from.sin()), "piece {k}");
        if k > 0 {
            assert_eq!(w.from, p[k - 1].to, "piece {k} tiles");
            assert_abs_diff_eq!(w.from, k as f64 * PI, epsilon = CUT);
        }
    }
}

#[test]
fn the_cuts_are_the_times_roots_returns_bit_for_bit() {
    // (t + 2)(t - 1)(t - 3): roots -2, 1, 3, so four pieces; the cuts are `roots`' own, not a re-found root.
    let g = |t: f64| (t + 2.0) * (t - 1.0) * (t - 3.0);
    let want = roots(-5.0, 5.0, 1.0, |t| Ok(g(t))).expect("valid");
    assert_eq!(want.len(), 3);
    let p = cut(-5.0, 5.0, 1.0, false, g);
    let ends: Vec<_> = p.iter().map(|w| w.to).collect();
    let starts: Vec<_> = p.iter().map(|w| w.from).collect();
    let times: Vec<_> = want.iter().map(|r| r.0).collect();
    assert_eq!((&starts[1..], &ends[..3]), (&times[..], &times[..]));
    assert_eq!((starts[0], ends[3]), (-5.0, 5.0));
}

#[test]
fn least_of_a_parabola_between_samples_is_within_the_bounds() {
    // (t - a)^2 + c on [0, 5], samples 1 s apart, a = 2.3456789 between 2 and 3: least c at a. The least sample
    // (t = 2) has c + 0.119, so a wrong implementation that stops at samples fails both bounds.
    let (a, c) = (2.3456789, 0.5);
    let g = |t: f64| (t - a).powi(2) + c;
    let p = cut(0.0, 5.0, 1.0, true, g);
    assert_eq!(p.len(), 1);
    assert_abs_diff_eq!(p[0].at, a, epsilon = AT);
    assert_eq!(p[0].value, g(p[0].at));
    assert!(p[0].value >= c && p[0].value <= c + 2.0 * VALUE, "{:?}", p[0]);
}

#[test]
fn least_of_a_monotone_piece_is_its_end_exactly() {
    // t + 1 rises, so its least is at t0 (1); 10 - t falls, so at t1 (6).
    let rising = cut(0.0, 4.0, 1.0, true, |t| t + 1.0);
    let falling = cut(0.0, 4.0, 1.0, true, |t| 10.0 - t);
    assert_eq!(rising, [Piece { from: 0.0, to: 4.0, at: 0.0, value: 1.0 }]);
    assert_eq!(falling, [Piece { from: 0.0, to: 4.0, at: 4.0, value: 6.0 }]);
}

#[test]
fn least_of_each_piece_of_t_squared_minus_one() {
    // t^2 - 1 on [-3, 3], samples 1.5 apart: roots -1 and 1. The outer pieces are monotone (falling to, rising
    // from, the roots), so their least is at the end by the root: `to` of the first, `from` of the last. The middle
    // one's least is -1 at 0; the value at `from` (about 0) would fail it.
    let p = cut(-3.0, 3.0, 1.5, true, |t| t * t - 1.0);
    assert_eq!(p.len(), 3);
    assert_eq!(p[0].at, p[0].to);
    assert_eq!(p[2].at, p[2].from);
    assert_abs_diff_eq!(p[0].at, -1.0, epsilon = CUT);
    assert_abs_diff_eq!(p[2].at, 1.0, epsilon = CUT);
    assert_abs_diff_eq!(p[1].at, 0.0, epsilon = AT);
    assert!(p[1].value >= -1.0 && p[1].value <= -1.0 + 2.0 * VALUE, "{:?}", p[1]);
}

#[test]
fn a_margin_touching_zero_is_one_piece_with_its_least_near_zero() {
    // (t - a)^2 >= 0 never changes sign at a sample, so one piece; its least is 0 at a, within 2 * 1.25e-7.
    let a = 2.3456789;
    let p = cut(0.0, 5.0, 1.0, true, |t| (t - a).powi(2));
    assert_eq!(p.len(), 1);
    assert_abs_diff_eq!(p[0].at, a, epsilon = AT);
    assert!(p[0].value >= 0.0 && p[0].value <= 2.0 * VALUE, "{:?}", p[0]);
}

#[test]
fn two_sign_changes_in_one_part_are_not_cut() {
    // (t - 12)(t - 17) on [0, 40] in parts of 10: both roots lie in [10, 20], so it keeps its sign at the ends
    // and `roots` misses them (ADR 0054's known limit): one piece, value g(0) = 204.
    let p = cut(0.0, 40.0, 10.0, false, |t| (t - 12.0) * (t - 17.0));
    assert_eq!(p, [Piece { from: 0.0, to: 40.0, at: 0.0, value: 204.0 }]);
}

#[test]
fn an_error_from_g_is_returned_as_it_is() {
    // Parts of 1 s on [0, 5]: g is read at 0, 1, 2, ... and fails at the third read.
    let mut calls = 0;
    let got = pieces(0.0, 5.0, 1.0, false, |_| {
        calls += 1;
        if calls == 3 { Err(PropagationError::MaxSteps) } else { Ok(1.0) }
    });
    assert_eq!(got, Err(PropagationError::MaxSteps));
    assert_eq!(calls, 3);
}

#[test]
fn equal_ends_are_one_piece_of_no_length_at_t0() {
    for least in [false, true] {
        assert_eq!(
            cut(3.0, 3.0, 1.0, least, |t| t - 1.0),
            [Piece { from: 3.0, to: 3.0, at: 3.0, value: 2.0 }],
            "least {least}"
        );
    }
}
