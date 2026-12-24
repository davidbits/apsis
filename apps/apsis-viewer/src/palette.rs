//! Finding a name among many as one types (ADR 0059 item 6).

/// Names to be found, ready for searching.
pub struct Names(Vec<String>);

impl Names {
    /// Of `names`, whose places in the order given are what [`Names::find`] returns.
    #[must_use]
    pub fn new<S: AsRef<str>>(names: impl IntoIterator<Item = S>) -> Self {
        Self(names.into_iter().map(|name| name.as_ref().to_lowercase()).collect())
    }

    /// The places from `from` on of the names that hold every word of `text`, in any order and any case: first those
    /// that begin with the first word, then those with a word that does, then the rest.
    #[must_use]
    pub fn find(&self, text: &str, from: usize) -> Vec<usize> {
        let text = text.to_lowercase();
        let mut words = text.split_whitespace();
        let Some(first) = words.next() else { return (from..self.0.len()).collect() };
        let rest: Vec<_> = words.collect();
        let mut ranks = [vec![], vec![], vec![]];
        for (k, name) in self.0.iter().enumerate().skip(from) {
            let Some(at) = name.find(first) else { continue };
            if rest.iter().all(|word| name.contains(word)) {
                let begins = |at: usize| !name[..at].ends_with(char::is_alphanumeric);
                let rank = if at == 0 {
                    0
                } else if begins(at) || name.match_indices(first).any(|(at, _)| begins(at)) {
                    1
                } else {
                    2
                };
                ranks[rank].push(k);
            }
        }
        ranks.concat()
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
        assert_eq!(names.find("leo", 3), [3, 4]);
    }
}
