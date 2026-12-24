//! Reduction of a series to what its pixel columns can show, keeping every column's extremes (ADR 0059 item 5).

/// A series over time.
pub struct Curve {
    /// Seconds from the run's start, ascending.
    pub x: Vec<f64>,
    /// As many values.
    pub y: Vec<f64>,
}

impl Curve {
    /// The least and the greatest finite value on the points of `line`; `None` without one.
    #[must_use]
    pub fn extremes(line: &[[f64; 2]]) -> Option<[f64; 2]> {
        let values = line.iter().map(|p| p[1]).filter(|y| y.is_finite());
        let [least, most] =
            values.fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], y| [a.min(y), b.max(y)]);
        (least <= most).then_some([least, most])
    }
}

/// The least and the greatest of `values`; `None` when one is not finite. Eight abreast, which the compiler makes vector
/// instructions of: a long series is on show whole.
fn extremes(values: &[f64]) -> Option<[f64; 2]> {
    let (eights, rest) = values.as_chunks::<8>();
    let start = ([f64::INFINITY; 8], [f64::NEG_INFINITY; 8], true);
    let add = |(mut least, mut most, mut finite): ([f64; 8], [f64; 8], bool), eight: &[f64]| {
        for ((v, least), most) in eight.iter().zip(&mut least).zip(&mut most) {
            *least = if *v < *least { *v } else { *least };
            *most = if *v > *most { *v } else { *most };
            finite &= v.is_finite();
        }
        (least, most, finite)
    };
    let (least, most, finite) = add(eights.iter().fold(start, |all, eight| add(all, eight)), rest);
    let least = least.into_iter().fold(f64::INFINITY, f64::min);
    finite.then(|| [least, most.into_iter().fold(f64::NEG_INFINITY, f64::max)])
}

/// The polyline to draw for `y` over ascending `x`, on `range` of `x` drawn `columns` pixels wide.
///
/// Each column keeps its first, lowest, highest and last point, or all when there are no more than four, as does the
/// nearest point outside each end of `range`. A non-finite `y` comes back as NaN.
///
/// # Panics
/// If `range` is reversed, or `y` is shorter than the part of `x` on show.
#[must_use]
pub fn reduce(x: &[f64], y: &[f64], range: (f64, f64), columns: usize) -> Vec<[f64; 2]> {
    let (low, high) = range;
    let mut next = x.partition_point(|&v| v < low);
    let end = x.partition_point(|&v| v <= high);
    // `high` is in the last one.
    let column =
        |v: f64| ((v - low) / (high - low) * columns as f64).floor().min(columns as f64 - 1.0);
    let point = |i: usize| [x[i], if y[i].is_finite() { y[i] } else { f64::NAN }];
    let mut line: Vec<_> = next.checked_sub(1).map(point).into_iter().collect();
    while next < end {
        let own = column(x[next]);
        // The first point is in its own column, also where `range` has no length and `own` is NaN.
        let len = 1 + x[next + 1..end].partition_point(|&v| column(v).total_cmp(&own).is_le());
        let chunk = next..next + len;
        next = chunk.end;
        if len <= 4 {
            line.extend(chunk.map(point));
            continue;
        }
        let values = &y[chunk.clone()];
        let mut kept: Vec<_> = if let Some([least, most]) = extremes(values) {
            let first = |of: &dyn Fn(f64) -> bool| values.iter().position(|v| of(*v));
            let places = [Some(0), first(&|v| v <= least), first(&|v| v >= most), Some(len - 1)];
            places.into_iter().flatten().map(|k| chunk.start + k).collect()
        } else {
            let finite = || chunk.clone().filter(|&i| y[i].is_finite());
            let by_y = |&a: &usize, &b: &usize| y[a].total_cmp(&y[b]);
            let gaps = chunk.clone().filter(|&i| !y[i].is_finite());
            let ends = [finite().next(), finite().next_back()];
            let places = [finite().min_by(by_y), finite().max_by(by_y)];
            gaps.chain(ends.into_iter().chain(places).flatten()).collect()
        };
        kept.sort_unstable();
        kept.dedup();
        line.extend(kept.into_iter().map(point));
    }
    line.extend((end < x.len()).then(|| point(end)));
    line
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp(n: u32) -> Vec<f64> {
        (0..n).map(f64::from).collect()
    }

    #[test]
    fn one_point_comes_back() {
        assert_eq!(reduce(&[1.0], &[2.0], (0.0, 3.0), 10), [[1.0, 2.0]]);
    }

    #[test]
    fn a_spike_of_one_sample_is_kept() {
        let x = ramp(100_000);
        let mut y = vec![0.0; x.len()];
        y[54_321] = 7.0;
        let line = reduce(&x, &y, (0.0, 99_999.0), 100);
        assert!(line.contains(&[54_321.0, 7.0]));
    }

    #[test]
    fn a_gap_is_kept_and_is_no_extreme() {
        let y = [1.0, 0.0, f64::INFINITY, 3.0, 4.0, 2.0];
        let line = reduce(&ramp(6), &y, (0.0, 5.0), 1);
        let x: Vec<f64> = line.iter().map(|p| p[0]).collect();
        assert_eq!(x, [0.0, 1.0, 2.0, 4.0, 5.0]);
        assert!(line[2][1].is_nan());
    }

    #[test]
    fn more_columns_than_points_returns_the_points() {
        let line = reduce(&ramp(4), &[5.0, 6.0, 7.0, 8.0], (0.0, 4000.0), 800);
        assert_eq!(line, [[0.0, 5.0], [1.0, 6.0], [2.0, 7.0], [3.0, 8.0]]);
    }

    #[test]
    fn a_million_points_keep_each_columns_extremes() {
        let x = ramp(1_000_000);
        let y: Vec<f64> = x.iter().map(|v| (v * 0.7).sin() * v).collect();
        let line = reduce(&x, &y, (0.0, 1_000_000.0), 1000);
        assert!(line.len() <= 4002);
        let extremes = |values: &mut dyn Iterator<Item = f64>| {
            values.fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)))
        };
        for (column, input) in y.chunks(1000).enumerate() {
            let left = column as f64 * 1000.0;
            let mut kept =
                line.iter().filter(|p| (left..left + 1000.0).contains(&p[0])).map(|p| p[1]);
            assert_eq!(extremes(&mut kept), extremes(&mut input.iter().copied()));
        }
    }

    #[test]
    fn the_nearest_neighbours_outside_the_range_are_kept() {
        let y = [9.0, 8.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];
        let line = reduce(&ramp(9), &y, (2.0, 6.0), 1);
        assert_eq!(line, [[1.0, 8.0], [2.0, 1.0], [6.0, 5.0], [7.0, 6.0]]);
    }

    #[test]
    fn columns_are_counted_from_the_left_edge_of_the_range() {
        let x: Vec<f64> = (10..=20).map(f64::from).collect();
        let line = reduce(&x, &x, (10.0, 20.0), 2);
        assert_eq!(line, [[10.0, 10.0], [14.0, 14.0], [15.0, 15.0], [20.0, 20.0]]);
    }
}
