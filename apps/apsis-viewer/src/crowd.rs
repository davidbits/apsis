//! The marks along a track, bounded by balls when a run is made ready, so that a frame goes only through as many as can
//! be told apart in it: 1e5 of them may be on one pixel.

use std::ops::Range;

use nalgebra::Vector3;

/// Marks in the smallest ball.
const BLOCK: usize = 16;

/// It holds some of the marks.
#[derive(Clone, Copy, Debug)]
pub struct Ball {
    /// m about the frame's centre.
    pub centre: Vector3<f64>,
    /// m.
    pub radius: f64,
}

/// What a view shows of a ball.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    /// Nothing: it is out of sight.
    Unseen,
    /// All of it at one place.
    Point,
    /// Its marks at several.
    Wide,
}

/// One spacecraft's marks, in time order.
pub struct Crowd {
    /// Their places among the run's marks.
    marks: Vec<usize>,
    /// The balls about each [`BLOCK`] of them, then those about each two of the level before, up to one.
    levels: Vec<Vec<Ball>>,
}

/// About all of `balls`.
fn about(balls: &[Ball]) -> Ball {
    let centre = balls.iter().map(|b| b.centre).sum::<Vector3<f64>>() / balls.len() as f64;
    let reach = balls.iter().map(|b| (b.centre - centre).norm() + b.radius);
    Ball { centre, radius: reach.fold(0.0, f64::max) }
}

impl Crowd {
    /// Of `marks`, which are in order, by their `places`, m.
    #[must_use]
    pub fn new(marks: Vec<usize>, places: &[Vector3<f64>]) -> Self {
        let single = |k: &usize| Ball { centre: places[*k], radius: 0.0 };
        let block = |block: &[usize]| about(&block.iter().map(single).collect::<Vec<_>>());
        let mut levels = vec![marks.chunks(BLOCK).map(block).collect::<Vec<_>>()];
        while let Some(last) = levels.last().filter(|last| last.len() > 1) {
            levels.push(last.chunks(2).map(about).collect());
        }
        Self { marks, levels }
    }

    /// Those of its marks that are `among` the run's and in sight by `size`, in order: together where they are at one
    /// place, else one by one.
    pub fn groups(&self, among: &Range<usize>, size: impl Fn(&Ball) -> Size) -> Vec<&[usize]> {
        let own = [among.start, among.end].map(|end| self.marks.partition_point(|k| *k < end));
        let mut groups = vec![];
        let mut next = vec![(self.levels.len() - 1, 0)];
        while let Some((level, k)) = next.pop() {
            let length = BLOCK << level;
            let (from, to) = (own[0].max(k * length), own[1].min((k + 1) * length));
            if from >= to {
                continue;
            }
            match size(&self.levels[level][k]) {
                Size::Unseen => {}
                Size::Point => groups.push(&self.marks[from..to]),
                Size::Wide if level == 0 => groups.extend(self.marks[from..to].chunks(1)),
                Size::Wide => next.extend([(level - 1, 2 * k + 1), (level - 1, 2 * k)]),
            }
        }
        groups
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    /// Marks 1 m apart along x, every other one of the run's.
    fn line(count: usize) -> (Crowd, Vec<Vector3<f64>>) {
        let places: Vec<_> = (0..2 * count).map(|k| Vector3::x() * (k / 2) as f64).collect();
        (Crowd::new((0..count).map(|k| 2 * k).collect(), &places), places)
    }

    #[test]
    fn every_mark_asked_for_is_in_one_group_whose_ball_holds_it() {
        let (crowd, places) = line(1000);
        for reach in [0.0, 5.0, 40.0, 1e4] {
            let size = |ball: &Ball| if ball.radius <= reach { Size::Point } else { Size::Wide };
            let groups = crowd.groups(&(101..1500), size);
            // The even ones from 102 to 1498.
            assert!(groups.concat().into_iter().eq((51..750).map(|k| 2 * k)), "{reach}");
            for group in groups {
                let length = (places[group[group.len() - 1]] - places[group[0]]).norm();
                assert!(length <= 2.0 * reach, "{length} m at one place of {reach} m");
            }
        }
    }

    #[test]
    fn a_hundred_thousand_at_one_place_or_out_of_sight_are_not_gone_through() {
        let (crowd, _) = line(100_000);
        let looked = Cell::new(0);
        let count = |size: Size| {
            looked.set(looked.get() + 1);
            size
        };
        assert_eq!(crowd.groups(&(0..200_000), |_| count(Size::Point)).len(), 1);
        assert_eq!(crowd.groups(&(0..200_000), |_| count(Size::Unseen)).len(), 0);
        assert_eq!(looked.get(), 2);
        // About the one place in sight only.
        let near = |ball: &Ball| (ball.centre.x - 5e4).abs() <= ball.radius + 10.0;
        let size = |ball: &Ball| count(if near(ball) { Size::Wide } else { Size::Unseen });
        let seen = crowd.groups(&(0..200_000), size).concat();
        assert!(seen.contains(&100_000) && seen.len() < 100, "{}", seen.len());
        assert!(looked.get() < 100, "{}", looked.get());
    }

    #[test]
    fn a_spacecraft_without_marks_has_no_groups() {
        assert_eq!(Crowd::new(vec![], &[]).groups(&(0..0), |_| Size::Wide).len(), 0);
    }
}
