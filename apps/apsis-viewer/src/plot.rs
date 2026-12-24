//! Reduction of a series to what its pixel columns can show, keeping every column's extremes (ADR 0059 item 5).

/// The polyline to draw for `y` over `x` (ascending, as long as `y`) on the interval `range` of `x`,
/// `columns` pixels wide.
///
/// Each column keeps its first, lowest, highest and last point, and the nearest point outside each
/// end of `range` is kept too. If no column holds more than four points, none is dropped. A
/// non-finite `y` comes back as NaN, where the drawer breaks the line.
///
/// # Panics
/// If `y` is shorter than the part of `x` on show.
#[must_use]
pub fn reduce(x: &[f64], y: &[f64], range: (f64, f64), columns: usize) -> Vec<[f64; 2]> {
    let (low, high) = range;
    let start = x.partition_point(|&v| v < low).saturating_sub(1);
    let end = x.len().min(x.partition_point(|&v| v <= high) + 1);
    // The neighbours outside the range get columns of their own.
    let column = |v: f64| {
        if v < low {
            -1.0
        } else if v > high {
            f64::INFINITY
        } else {
            let pixel = (v - low) / (high - low) * columns as f64;
            // `high` itself belongs to the last column.
            pixel.floor().min(columns as f64 - 1.0)
        }
    };
    let point = |i: usize| [x[i], if y[i].is_finite() { y[i] } else { f64::NAN }];
    let by_column = || x[start..end].chunk_by(|&a, &b| column(a).total_cmp(&column(b)).is_eq());
    if by_column().all(|chunk| chunk.len() <= 4) {
        return (start..end).map(point).collect();
    }
    let by_y = |&a: &usize, &b: &usize| y[a].total_cmp(&y[b]);
    let mut line = Vec::new();
    let mut next = start;
    for chunk in by_column() {
        let indices = next..next + chunk.len();
        next = indices.end;
        let finite = || indices.clone().filter(|&i| y[i].is_finite());
        let kept =
            [finite().next(), finite().min_by(by_y), finite().max_by(by_y), finite().next_back()];
        let shown = indices.clone().filter(|&i| !y[i].is_finite() || kept.contains(&Some(i)));
        line.extend(shown.map(point));
    }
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
        let line = reduce(&ramp(3), &[5.0, 6.0, 7.0], (0.0, 2.0), 800);
        assert_eq!(line, [[0.0, 5.0], [1.0, 6.0], [2.0, 7.0]]);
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

    #[test]
    fn a_neighbour_outside_the_range_is_in_no_column() {
        let x = [9.0, 15.0, 16.0, 17.0, 18.0, 19.0];
        let line = reduce(&x, &x, (10.0, 20.0), 2);
        assert_eq!(line, [[9.0, 9.0], [15.0, 15.0], [19.0, 19.0]]);
    }
}
