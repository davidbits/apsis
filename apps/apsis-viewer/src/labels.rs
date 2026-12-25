//! Labels in the scene that neither overlap nor flicker (ADR 0059 item 3).

use std::collections::HashMap;
use std::hash::Hash;

/// A label that is wanted, in points.
#[derive(Clone, Copy, Debug)]
pub struct Wanted<K> {
    /// What it names, the same from frame to frame.
    pub key: K,
    /// Lower ranks are placed first.
    pub rank: u8,
    /// The marker it names.
    pub at: [f32; 2],
    /// Its text's width and height.
    pub size: [f32; 2],
}

/// Left, top, right and bottom, points.
pub type Area = [f32; 4];

/// From a marker's middle to its label, points.
const OFF: f32 = 9.0;
/// A label's plate is this much larger than its text on each side, points.
pub const PLATE: f32 = 2.0;

/// The labels of the frame before, which keep their places while those are free.
pub struct Labels<K> {
    shown: HashMap<K, usize>,
}

impl<K> Default for Labels<K> {
    fn default() -> Self {
        Self { shown: HashMap::new() }
    }
}

/// The places a label may have about its marker: above and below on the right, then on the left.
fn slots(at: [f32; 2], [w, h]: [f32; 2]) -> [Area; 4] {
    let [right, left] = [at[0] + OFF, at[0] - OFF - w];
    let [above, below] = [at[1] - 8.0 - h, at[1] + 8.0];
    [[right, above], [right, below], [left, above], [left, below]]
        .map(|[x, y]| [x, y, x + w, y + h])
}

fn apart(a: &Area, b: &Area) -> bool {
    a[2] + PLATE <= b[0] - PLATE
        || b[2] + PLATE <= a[0] - PLATE
        || a[3] + PLATE <= b[1] - PLATE
        || b[3] + PLATE <= a[1] - PLATE
}

impl<K: Copy + Eq + Hash + Ord> Labels<K> {
    /// Goes on with other keys for the same things; one without is forgotten.
    pub fn rename(&mut self, key: impl Fn(K) -> Option<K>) {
        let shown = std::mem::take(&mut self.shown).into_iter();
        self.shown = shown.filter_map(|(old, slot)| Some((key(old)?, slot))).collect();
    }

    /// Where the texts of `wanted` go within `view`, in their order; `None` for one that yields to others. Nothing
    /// covers an area of `taken`. A label shown before stays, unless one of a lower rank takes its place.
    pub fn place(
        &mut self,
        wanted: &[Wanted<K>],
        view: Area,
        mut taken: Vec<Area>,
    ) -> Vec<Option<Area>> {
        let mut order: Vec<_> = (0..wanted.len()).collect();
        order.sort_by_key(|&k| {
            let Wanted { key, rank, .. } = wanted[k];
            (rank, !self.shown.contains_key(&key), key)
        });
        let mut places = vec![None; wanted.len()];
        let mut shown = HashMap::new();
        for k in order {
            let slots = slots(wanted[k].at, wanted[k].size);
            let before = self.shown.get(&wanted[k].key).copied();
            let free = |slot: &usize| {
                let area = &slots[*slot];
                area[0] >= view[0]
                    && area[1] >= view[1]
                    && area[2] <= view[2]
                    && area[3] <= view[3]
                    && taken.iter().all(|t| apart(t, area))
            };
            if let Some(slot) = before.into_iter().chain(0..slots.len()).find(free) {
                taken.push(slots[slot]);
                shown.insert(wanted[k].key, slot);
                places[k] = Some(slots[slot]);
            }
        }
        self.shown = shown;
        places
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const VIEW: Area = [0.0, 0.0, 1000.0, 600.0];

    fn wanted(key: usize, rank: u8, at: [f32; 2]) -> Wanted<usize> {
        Wanted { key, rank, at, size: [60.0, 14.0] }
    }

    #[test]
    fn a_thousand_labels_never_overlap_and_the_lower_ranks_are_all_there() {
        // A spiral, dense in the middle.
        let wanted: Vec<_> = (0..1000_u16)
            .map(|k| {
                let (turn, out) = (f32::from(k) * 0.7, f32::from(k) * 0.25);
                wanted(
                    k.into(),
                    u8::from(k % 250 != 0),
                    [500.0 + out * turn.cos(), 300.0 + out * turn.sin()],
                )
            })
            .collect();
        let places = Labels::default().place(&wanted, VIEW, vec![]);
        let shown: Vec<_> = places.iter().flatten().collect();
        assert!(shown.len() > 20, "{}", shown.len());
        for (k, a) in shown.iter().enumerate() {
            assert!(shown[..k].iter().all(|b| apart(a, b)), "{a:?}");
        }
        assert!(places.iter().step_by(250).all(Option::is_some));
    }

    #[test]
    fn a_label_keeps_its_place_when_markers_move_or_come() {
        let mut labels = Labels::default();
        let [a, b] = [[100.0, 100.0], [100.0, 104.0]];
        let first = labels.place(&[wanted(5, 1, a)], VIEW, vec![]);
        // The new one is first by key, yet it is the one that yields.
        let both = labels.place(&[wanted(1, 1, b), wanted(5, 1, a)], VIEW, vec![]);
        assert_eq!(both[1], first[0]);
        assert_ne!(both[0], None);
        // Pushed aside once, it does not jump back when the way is free.
        let alone = labels.place(&[wanted(1, 1, b)], VIEW, vec![]);
        assert_eq!(alone[0], both[0]);
    }

    #[test]
    fn at_the_edge_a_label_goes_to_the_other_side_and_nothing_covers_what_is_taken() {
        let edge = Labels::default().place(&[wanted(0, 0, [990.0, 5.0])], VIEW, vec![]);
        assert_eq!(edge[0], Some([921.0, 13.0, 981.0, 27.0]));
        assert_eq!(
            Labels::default().place(&[wanted(0, 0, [500.0, 300.0])], VIEW, vec![VIEW]),
            [None]
        );
    }
}
