//! A search for the bodies alone that left the paths the last one took them to follow.
//!
//! Between two searches of every body a blow sends a few off their paths. Each of them looks for its neighbours again, from where it is and as it moves now, and
//! every other body's pairs stand: what those could meet was found for as long as they keep to their paths, which they do. Searched again in full for each, a heap of
//! 5,120 cubes that tumbles down was searched four times where once was due, for a tenth of its bodies.

use kn_body::BodyEntry;
use rayon::prelude::*;

use super::{Broad, CHUNK, FAT, swept};
use crate::Now;
use crate::path::Path;

impl Broad {
    /// Reads every body as [`Broad::track`] does and gives those that have strayed, sorted; `None` where bodies came, went or were moved by hand since the last
    /// search, or where more than one in three of those awake have: a full one is as cheap then.
    pub fn strayed(
        &self,
        now: &mut Vec<Now>,
        bodies: &[BodyEntry],
        moves: u64,
        (elapsed, step): (f64, f64),
        read: impl Fn(usize) -> Now + Sync,
    ) -> Option<Vec<usize>> {
        let n = bodies.len();
        if self.tight.len() != n || self.moves != moves || self.paths.len() != n {
            return None;
        }
        now.resize(n, Now::default());
        let strayed: Vec<usize> = now
            .par_iter_mut()
            .enumerate()
            .with_min_len(CHUNK)
            .filter_map(|(b, slot)| {
                *slot = read(b);
                (slot.awake && bodies.get(b).is_some_and(|e| self.escaped(b, e, slot, elapsed, step))).then_some(b)
            })
            .collect();
        let awake = now.iter().filter(|n| n.awake).count();
        (strayed.len() * 3 <= awake).then_some(strayed)
    }

    /// [`Broad::refresh`] for the `strayed` bodies alone (sorted), read into `now` already, `elapsed` seconds after the last search of every body.
    pub fn refresh_strayed(
        &mut self,
        now: &[Now],
        (bodies, groups): (&[BodyEntry], &[u32]),
        strayed: &[usize],
        (elapsed, dt): (f64, f64),
    ) {
        let mut moved = Vec::new();
        for &b in strayed {
            let (Some(now), Some(path), Some(tight)) = (now.get(b), self.paths.get_mut(b), self.tight.get_mut(b))
            else {
                continue;
            };
            *path = Path::after(now, elapsed);
            *tight = swept(bodies, b, now, dt);
            let whole = tight.map(|t| t.whole());
            let within = whole.zip(self.fat.get(b).copied().flatten()).is_some_and(|(whole, fat)| fat.contains(&whole));
            if !within {
                moved.push((b, whole.map(|w| w.grown(FAT))));
            }
        }
        if !moved.is_empty() {
            self.update(&moved, groups);
        }
    }

    /// Candidate pairs, as [`Broad::pairs`] gives them, with a side in `strayed` (by body): those that the two could sweep, whichever of them set off when.
    #[must_use]
    pub fn pairs_of(
        &self,
        strayed: &[bool],
        now: &[Now],
        jointed: &[(usize, usize)],
        ignored: &[(usize, usize)],
        groups: &[u32],
    ) -> Vec<(usize, usize)> {
        let of = |x: usize| strayed.get(x).copied().unwrap_or(false);
        let whole = |x: usize| self.tight.get(x).copied().flatten().map(|t| t.whole());
        self.candidates((now, jointed, ignored, groups), |a, b| {
            (of(a) || of(b)) && whole(a).zip(whole(b)).is_some_and(|(x, y)| x.overlaps(&y))
        })
    }
}
