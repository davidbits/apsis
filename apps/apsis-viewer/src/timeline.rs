//! The timeline's window onto a run, and what a lane shows in it (ADR 0059 item 2). Times are seconds from the run's
//! start, places are points from the timeline's left end.

use hifitime::Epoch;

use crate::events::Events;

/// The least length of a [`Window`], s.
const LEAST: f64 = 1.0;
/// What is narrower is drawn this wide, points, and may join its neighbours.
pub const NARROW: f64 = 4.0;
/// Neighbours join within a stretch of this many points, so that their counts have room.
const CROWD: f64 = 48.0;

/// The part of a run that the timeline shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Window {
    /// Its start.
    pub from: f64,
    /// Its length.
    pub length: f64,
    /// The run's length.
    total: f64,
}

impl Window {
    /// All of a run of `total` s.
    #[must_use]
    pub fn new(total: f64) -> Self {
        Self { from: 0.0, length: total, total }
    }

    /// Goes on with a run that is now `total` s long: whole if it was.
    pub fn resize(&mut self, total: f64) {
        if self.is_whole() {
            *self = Self::new(total);
        }
        self.total = total;
        self.length = self.length.min(total);
        self.pan(0.0);
    }

    /// Whether it is the whole run.
    #[must_use]
    pub fn is_whole(&self) -> bool {
        self.length >= self.total
    }

    /// Whether it reaches the run's end.
    #[must_use]
    pub fn ends(&self) -> bool {
        self.from >= self.total - self.length
    }

    /// Multiplies the length by `factor`, from the whole run down to 1 s; `about` stays where it is, as far as the
    /// run's ends allow.
    pub fn zoom(&mut self, factor: f64, about: f64) {
        let share = (about - self.from) / self.length;
        self.length = (self.length * factor).max(LEAST).min(self.total);
        self.from = about - share * self.length;
        self.pan(0.0);
    }

    /// Moves on by `by` s, within the run.
    pub fn pan(&mut self, by: f64) {
        self.from = (self.from + by).min(self.total - self.length).max(0.0);
    }

    /// Moves so that `at` is in the middle, unless it is in sight.
    pub fn reveal(&mut self, at: f64) {
        if at < self.from || at > self.from + self.length {
            self.from = at - self.length / 2.0;
            self.pan(0.0);
        }
    }

    /// The place of `at` in a timeline `width` points wide.
    #[must_use]
    pub fn place(&self, at: f64, width: f64) -> f64 {
        (at - self.from) / self.length * width
    }

    /// The time at `place` in a timeline `width` points wide.
    #[must_use]
    pub fn time(&self, place: f64, width: f64) -> f64 {
        self.from + place / width * self.length
    }

    /// The multiples of `step` in sight.
    pub fn ticks(&self, step: f64) -> impl Iterator<Item = f64> + use<> {
        let end = self.from + self.length;
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "from 0")]
        let first = (self.from / step).ceil() as u64;
        (first..).map(move |k| k as f64 * step).take_while(move |t| *t <= end)
    }
}

/// A lane's events by their times, the ends of what is known of it where an event was under way there.
pub struct Row {
    /// Begin and end, equal for an instant.
    spans: Vec<[f64; 2]>,
}

/// What is drawn in a lane at one place: one event, or neighbours too close to tell apart.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Item {
    /// From where to where; equal for one instant. May reach past the timeline's ends.
    pub x: [f64; 2],
    /// Its first event's place in the lane.
    pub first: usize,
    /// How many events it stands for.
    pub count: usize,
    /// Points free to its right, up to the next item or the timeline's end.
    pub room: f64,
}

impl Row {
    /// The rows of `events`' lanes in a run from `start`.
    #[must_use]
    pub fn of(events: &Events, start: Epoch) -> Vec<Self> {
        let seconds = |at: Epoch| (at - start).to_seconds();
        let span = |k: &usize| [events.all[*k].at(), events.all[*k].end()].map(seconds);
        let rows = events.lanes.iter();
        rows.map(|lane| Self { spans: lane.events.iter().map(span).collect() }).collect()
    }

    /// How many events end before `window` and how many begin after it.
    #[must_use]
    pub fn outside(&self, window: &Window) -> [usize; 2] {
        let end = window.from + window.length;
        let begun = self.spans.partition_point(|s| s[0] <= end);
        [self.spans.partition_point(|s| s[1] < window.from), self.spans.len() - begun]
    }

    /// What `window` shows of the row in `width` points, from left to right.
    #[must_use]
    pub fn items(&self, window: &Window, width: f64) -> Vec<Item> {
        let reach = NARROW / width * window.length;
        let from = self.spans.partition_point(|s| s[1] < window.from - reach);
        // Of the run, not of the window, so that a pan does not deal the neighbours anew.
        #[expect(clippy::cast_possible_truncation, reason = "a count of stretches")]
        let crowd = |at: f64| (at / (CROWD / width * window.length)).floor() as i64;
        let end = self.spans.partition_point(|s| s[0] <= window.from + window.length + reach);
        let place = |k: usize| self.spans[k].map(|at| window.place(at, width));
        let narrow = |x: [f64; 2]| x[1] - x[0] < NARROW;
        let mut items = Vec::<Item>::new();
        let mut next = from;
        while next < end {
            let mut item = Item { x: place(next), first: next, count: 1, room: 0.0 };
            next += 1;
            let own = crowd(self.spans[item.first][0]);
            // In jumps, each to the last that begins near enough to the one before: 1e5 may join here.
            while narrow(place(next - 1)) {
                let near = |s: &[f64; 2]| {
                    window.place(s[0], width) - item.x[1] < NARROW && crowd(s[0]) == own
                };
                let mut to = next + self.spans[next..end].partition_point(near);
                // Nothing begins within a wide one, so that only the last can be wide; it is an item of its own.
                if to > next && !narrow(place(to - 1)) {
                    to -= 1;
                }
                if to == next {
                    break;
                }
                item.x[1] = place(to - 1)[1];
                next = to;
            }
            item.count = next - item.first;
            items.push(item);
        }
        let mut next = width;
        for item in items.iter_mut().rev() {
            item.room = (next - item.x[1]).max(0.0);
            next = item.x[0];
        }
        items
    }
}

/// The place in `items` of the one at `x`, the nearest within [`NARROW`] of it.
#[must_use]
pub fn hit(items: &[Item], x: f64) -> Option<usize> {
    let off = |item: &Item| (item.x[0] - x).max(x - item.x[1]).max(0.0);
    let near = items.iter().enumerate().filter(|(_, item)| off(item) <= NARROW);
    near.min_by(|a, b| off(a.1).total_cmp(&off(b.1))).map(|(k, _)| k)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zoom_keeps_what_it_is_about_and_stays_within_the_run_and_a_second() {
        let mut window = Window::new(1000.0);
        window.zoom(0.5, 250.0);
        assert_eq!((window.from, window.length), (125.0, 500.0));
        assert_eq!(window.place(250.0, 800.0), 200.0);
        window.zoom(1e-9, 250.0);
        assert_eq!((window.length, window.place(250.0, 800.0)), (1.0, 200.0));
        window.zoom(1e9, 250.0);
        assert_eq!(window, Window::new(1000.0));
    }

    #[test]
    fn pan_stops_at_the_ends_and_reveal_moves_only_when_it_must() {
        let mut window = Window { from: 400.0, length: 100.0, total: 1000.0 };
        window.reveal(450.0);
        assert_eq!(window.from, 400.0);
        window.reveal(700.0);
        assert_eq!(window.from, 650.0);
        window.pan(1e6);
        assert_eq!(window.from, 900.0);
        window.pan(-1e6);
        assert_eq!(window.from, 0.0);
    }

    #[test]
    fn a_run_that_grows_is_still_shown_whole_and_a_part_of_it_stays() {
        let mut window = Window::new(100.0);
        window.resize(200.0);
        assert_eq!(window, Window::new(200.0));
        window.zoom(0.5, 150.0);
        let shown = (window.from, window.length);
        window.resize(300.0);
        assert_eq!((window.from, window.length), shown);
        window.resize(120.0);
        assert_eq!((window.from, window.length), (20.0, 100.0));
    }

    #[test]
    fn a_run_shorter_than_a_second_is_shown_whole() {
        let mut window = Window::new(0.25);
        window.zoom(0.1, 0.1);
        assert_eq!(window, Window::new(0.25));
    }

    #[test]
    fn ticks_are_multiples_of_the_step_in_sight() {
        let window = Window { from: 59.0, length: 11.0, total: 1000.0 };
        assert_eq!(window.ticks(5.0).collect::<Vec<_>>(), [60.0, 65.0, 70.0]);
    }

    #[test]
    fn neighbours_join_into_a_count_and_part_when_zoomed() {
        // One point a second.
        let row = Row { spans: vec![[10.0; 2], [12.0; 2], [13.0; 2], [40.0, 70.0], [71.0; 2]] };
        let whole = Window::new(1000.0);
        let items = row.items(&whole, 1000.0);
        let seen: Vec<_> = items.iter().map(|i| (i.x, i.first, i.count, i.room)).collect();
        assert_eq!(
            seen,
            [([10.0, 13.0], 0, 3, 27.0), ([40.0, 70.0], 3, 1, 1.0), ([71.0, 71.0], 4, 1, 929.0)]
        );
        let near = Window { from: 11.0, length: 50.0, total: 1000.0 };
        let items = row.items(&near, 1000.0);
        let seen: Vec<_> = items.iter().map(|i| (i.x, i.first, i.count)).collect();
        assert_eq!(seen, [([20.0; 2], 1, 1), ([40.0; 2], 2, 1), ([580.0, 1180.0], 3, 1)]);
    }

    #[test]
    fn every_event_is_in_one_item_and_only_neighbours_apart_or_of_two_stretches_are_not_joined() {
        // Instants of which each other 500 are crowded, and every 97th an interval; one point a second.
        let mut at = 0.0;
        let span = |k: u32| {
            let apart = if (k / 500).is_multiple_of(2) { 0.05 } else { 0.013 * f64::from(k % 101) };
            at += f64::from(k % 13) * f64::from(k % 7) * apart;
            let from = at;
            at += if k.is_multiple_of(97) { 6.5 } else { 0.0 };
            [from, at]
        };
        let row = Row { spans: (0..5000).map(span).collect() };
        let window = Window::new(row.spans[4999][1]);
        let items = row.items(&window, window.length);
        assert!(items.len() > 500 && items.iter().any(|item| item.count > 20));
        let narrow = |k: usize| row.spans[k][1] - row.spans[k][0] < NARROW;
        // From an item's last event to the next one: whether they are to be one.
        let joins = |k: usize| {
            let [a, b] = [row.spans[k], row.spans[k + 1]];
            let crowd = |x: f64| (x / CROWD).floor();
            narrow(k)
                && narrow(k + 1)
                && b[0] - a[1] < NARROW
                && (crowd(a[0]) - crowd(b[0])).abs() < 0.5
        };
        let mut next = 0;
        for item in &items {
            assert_eq!(item.first, next);
            next += item.count;
            assert!((item.first..next - 1).all(joins), "{item:?}");
            assert!(next == 5000 || !joins(next - 1), "{item:?}");
            let ends = [row.spans[item.first][0], row.spans[next - 1][1]];
            assert!(item.x.iter().zip(ends).all(|(x, end)| (x - end).abs() < 1e-6));
        }
        assert_eq!(next, 5000);
    }

    #[test]
    fn events_outside_the_window_are_counted_on_their_side_and_one_across_it_on_neither() {
        let row = Row { spans: vec![[10.0; 2], [12.0; 2], [40.0, 70.0], [71.0; 2]] };
        let outside = |from| row.outside(&Window { from, length: 5.0, total: 1000.0 });
        assert_eq!([outside(20.0), outside(50.0), outside(66.0)], [[2, 2], [2, 1], [2, 0]]);
        assert_eq!(row.outside(&Window::new(1000.0)), [0, 0]);
    }

    #[test]
    fn a_hit_is_the_nearest_item_within_reach() {
        let item = |a, b| Item { x: [a, b], first: 0, count: 1, room: 0.0 };
        let items = [item(10.0, 10.0), item(16.0, 50.0)];
        for (x, found) in [(5.0, None), (12.0, Some(0)), (15.0, Some(1)), (30.0, Some(1))] {
            assert_eq!(hit(&items, x), found, "{x}");
        }
    }
}
