//! Finding a name among many as one types (ADR 0059 item 6).

use std::collections::HashMap;

/// Names to be found, ready for searching.
pub struct Names {
    /// Each name once: a run has many events of one name.
    texts: Vec<String>,
    /// By place, which of `texts` it has.
    places: Vec<usize>,
}

impl Names {
    /// Of `names`, whose places in the order given are what [`Names::find`] returns.
    #[must_use]
    pub fn new<S: AsRef<str>>(names: impl IntoIterator<Item = S>) -> Self {
        let mut known = HashMap::new();
        let places = names.into_iter().map(|name| {
            let next = known.len();
            *known.entry(name.as_ref().to_lowercase()).or_insert(next)
        });
        let places = places.collect();
        let mut texts = vec![String::new(); known.len()];
        for (text, k) in known {
            texts[k] = text;
        }
        Self { texts, places }
    }

    /// The places from `from` on of the names that hold every word of `text`, in any order and any case: first those
    /// that begin with the first word, then those with a word that does, then the rest.
    #[must_use]
    pub fn find(&self, text: &str, from: usize) -> Vec<usize> {
        let text = text.to_lowercase();
        let mut words = text.split_whitespace();
        let Some(first) = words.next() else { return (from..self.places.len()).collect() };
        let rest: Vec<_> = words.collect();
        let rank = |name: &String| {
            let at = name.find(first).filter(|_| rest.iter().all(|word| name.contains(word)))?;
            let begins = |at: usize| !name[..at].ends_with(char::is_alphanumeric);
            Some(if at == 0 {
                0
            } else if name.match_indices(first).any(|(at, _)| begins(at)) {
                1
            } else {
                2
            })
        };
        let ranks: Vec<Option<usize>> = self.texts.iter().map(rank).collect();
        let mut found = [vec![], vec![], vec![]];
        for (k, text) in self.places.iter().enumerate().skip(from) {
            if let Some(rank) = ranks[*text] {
                found[rank].push(k);
            }
        }
        found.concat()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_word_must_be_there_and_beginnings_come_first() {
        let names = Names::new(["Total burn", "Auburn", "burn of Leo", "leo", "mode of leo-2"]);
        for (text, found) in [
            ("BURN", vec![2, 0, 1]),
            ("leo burn", vec![2]),
            ("leo", vec![3, 2, 4]),
            ("  ", vec![0, 1, 2, 3, 4]),
            ("mars", vec![]),
        ] {
            assert_eq!(names.find(text, 0), found, "{text}");
        }
        // Each place of a name that several have.
        let twice = Names::new(["mode of leo", "burn", "Mode of Leo", "a mode"]);
        assert_eq!((twice.find("mode", 0), twice.find("mode", 1)), (vec![0, 2, 3], vec![2, 3]));
        assert_eq!(names.find("leo", 3), [3, 4]);
    }
}
