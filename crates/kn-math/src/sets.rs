//! Disjoint sets (union-find) whose roots do not depend on the order of the joins.

/// Disjoint sets over `0..n`: each set is named by its lowest member, so the sets and their names are the same
/// whatever order the joins come in, and a pass over them in index order is deterministic. Finding halves the path
/// as it goes (Tarjan & van Leeuwen, "Worst-case analysis of set union algorithms", *J. ACM* 31(2), 1984). An index
/// out of range is a set of its own, and joining it changes nothing.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    /// `n` sets of one member each.
    #[must_use]
    pub fn new(n: usize) -> Self {
        Self { parent: (0..n).collect() }
    }

    /// Starts again with `n` sets of one member each, keeping the storage.
    pub fn reset(&mut self, n: usize) {
        self.parent.clear();
        self.parent.extend(0..n);
    }

    /// Members.
    #[must_use]
    pub fn len(&self) -> usize {
        self.parent.len()
    }

    /// Whether there are no members.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.parent.is_empty()
    }

    /// The lowest member of `i`'s set.
    pub fn find(&mut self, mut i: usize) -> usize {
        while let Some(&p) = self.parent.get(i) {
            if p == i {
                break;
            }
            let grand = self.parent.get(p).copied().unwrap_or(p);
            if let Some(slot) = self.parent.get_mut(i) {
                *slot = grand;
            }
            i = grand;
        }
        i
    }

    /// Joins `a`'s and `b`'s sets, under the lower root; whether they were apart.
    pub fn join(&mut self, a: usize, b: usize) -> bool {
        let (ra, rb) = (self.find(a), self.find(b));
        let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
        match self.parent.get_mut(hi) {
            Some(slot) if lo != hi => {
                *slot = lo;
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::UnionFind;

    /// The sets and their names are the same whatever order the joins come in.
    #[test]
    fn sets_are_named_by_their_lowest_member_whatever_the_order() {
        let joins = [(5, 3), (3, 7), (1, 8), (8, 0), (6, 6), (2, 9)];
        let mut forward = UnionFind::new(10);
        let mut backward = UnionFind::new(10);
        for &(a, b) in &joins {
            forward.join(a, b);
        }
        for &(a, b) in joins.iter().rev() {
            backward.join(b, a);
        }
        let names: Vec<usize> = (0..10).map(|i| forward.find(i)).collect();
        assert_eq!(names, [0, 0, 2, 3, 4, 3, 6, 3, 0, 2]);
        assert_eq!(names, (0..10).map(|i| backward.find(i)).collect::<Vec<_>>());
        assert!(!forward.join(5, 7), "already one set");
        assert_eq!(forward.find(99), 99);
        assert!(!forward.join(99, 1));
    }
}
