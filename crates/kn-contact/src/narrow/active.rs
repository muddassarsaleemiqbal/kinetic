//! Contacts found again for the pairs that can change alone (`docs/decisions.md` §37; the detection spike,
//! `kinetic-research/spikes/detect`).
//!
//! Between edits and changes of sleep, a pair with no awake side is collided again from the same poses and the same
//! kept manifold as the step before, so its points come out the same, bit for bit, provided its manifold is kept
//! ([`Narrow::keeps`]): its normal is turned again by the same rotation, and its friction carried onto that same
//! normal returns itself. A pile asleep but for a few bodies then needs only its awake bodies' pairs found: the rest
//! of the set stands as it is.

use kn_units::Seconds;
use rayon::prelude::*;

use kn_body::BodyEntry;

use super::{NARROW_CHUNK, Narrow};
use crate::{ContactSet, Now};

/// Whether every pair in `contacts` with no awake side would keep its manifold if collided again now
/// ([`Narrow::keeps`]): then a search over the awake bodies' pairs alone finds what a full one would.
#[must_use]
pub fn sleepers_keep(contacts: &ContactSet, now: &[Now], bodies: &[BodyEntry], dt: Seconds) -> bool {
    let narrow = Narrow { dt: dt.value(), now, bodies };
    contacts.pairs().par_iter().with_min_len(NARROW_CHUNK).all(|p| {
        let awake = |b: usize| now.get(b).is_some_and(|n| n.awake);
        awake(p.a) || awake(p.b) || narrow.keeps(p.a, p.b, p.found)
    })
}

/// Of each pair in `contacts`, whether it has to be found again now: it has a side of the `strayed` (by body), or its bodies moved past one another too far to
/// keep its manifold ([`Narrow::keeps`]).
#[must_use]
pub fn stale(contacts: &ContactSet, strayed: &[bool], (now, bodies): (&[Now], &[BodyEntry]), dt: Seconds) -> Vec<bool> {
    let narrow = Narrow { dt: dt.value(), now, bodies };
    let of = |b: usize| strayed.get(b).copied().unwrap_or(false);
    let pairs = contacts.pairs().par_iter().with_min_len(NARROW_CHUNK);
    pairs.map(|p| of(p.a) || of(p.b) || !narrow.keeps(p.a, p.b, p.found)).collect()
}

/// The pairs at `runs` (indices into `contacts`, sorted: those with an awake side) found again as `pairs` (sorted
/// candidates, each with an awake side), warm-started from `contacts` as the full narrow phase is; every other pair
/// stands. In place when the same pairs touch with as many points; else the set is rebuilt in pair order through
/// `spare`, and `runs` names the new places.
pub fn narrow_active(
    contacts: &mut ContactSet,
    spare: &mut ContactSet,
    runs: &mut Vec<usize>,
    pairs: &[(usize, usize)],
    (now, bodies, dt): (&[Now], &[BodyEntry], f64),
) {
    let narrow = Narrow { dt, now, bodies };
    // Fast in-place path when the active candidate pairs match the active runs: turn kept runs in place and only
    // re-collide the subset whose relative motion exceeded `KEEP_SLACK`.
    let same_active = pairs.len() == runs.len()
        && pairs
            .par_iter()
            .zip(runs.par_iter())
            .with_min_len(NARROW_CHUNK * 2)
            .all(|(&(a, b), &idx)| contacts.pairs().get(idx).is_some_and(|p| (a, b) == (p.a, p.b)));
    if same_active {
        let mut dirty: Vec<usize> = runs
            .par_iter()
            .copied()
            .with_min_len(NARROW_CHUNK)
            .filter(|&idx| contacts.pairs().get(idx).is_none_or(|p| !narrow.keeps(p.a, p.b, p.found)))
            .collect();
        if dirty.is_empty() {
            contacts.turn_kept_runs(runs, now);
            return;
        }
        if dirty.len() * 5 <= runs.len() {
            let fresh = super::collide_indexed(contacts, &dirty, &narrow);
            contacts.turn_kept_runs(runs, now);
            let old_len = contacts.pairs().len();
            let same_counts = dirty.len() == fresh.pairs().len()
                && dirty.iter().zip(fresh.pairs()).all(|(&i, p)| {
                    contacts
                        .pairs()
                        .get(i)
                        .is_some_and(|old| (old.a, old.b, old.len_points()) == (p.a, p.b, p.len_points()))
                });
            if same_counts {
                contacts.patch(&mut dirty, &fresh, spare);
                return;
            }
            // Count changed: patch and rebuild `runs` only if pair indices shifted.
            contacts.patch(&mut dirty, &fresh, spare);
            if contacts.pairs().len() != old_len || !same_counts {
                let awake = |b: usize| now.get(b).is_some_and(|n| n.awake);
                *runs = contacts
                    .pairs()
                    .iter()
                    .enumerate()
                    .filter_map(|(i, p)| (awake(p.a) || awake(p.b)).then_some(i))
                    .collect();
            }
            return;
        }
    }
    let found = {
        let set: &ContactSet = contacts;
        let parts: Vec<ContactSet> = pairs
            .par_chunks(NARROW_CHUNK)
            .map(|chunk| {
                let mut part = ContactSet::default();
                let (mut manifolds, mut points) = (Vec::new(), Vec::new());
                let mut at = chunk.first().map_or(0, |&(a, b)| set.lower_bound(a, b));
                for &(a, b) in chunk {
                    let old = set.seek(&mut at, a, b);
                    if let Some(found) = narrow.collide(a, b, old, &mut manifolds, &mut points) {
                        part.push(a, b, &points, found);
                    }
                }
                part
            })
            .collect();
        let mut fresh = ContactSet::default();
        fresh.join(&parts);
        fresh
    };
    contacts.patch(runs, &found, spare);
}

/// For a search over several steps: when the candidates are the set's own pairs and every one keeps its manifold
/// ([`Narrow::keeps`]), each point's normal is turned and its friction carried as the full narrow phase would, and
/// `true`; else nothing changes and `false`.
pub fn refresh_kept(
    contacts: &mut ContactSet,
    pairs: &[(usize, usize)],
    now: &[Now],
    bodies: &[BodyEntry],
    dt: Seconds,
) -> bool {
    let narrow = Narrow { dt: dt.value(), now, bodies };
    let same = pairs.len() == contacts.pairs().len()
        && pairs
            .par_iter()
            .zip(contacts.pairs())
            .with_min_len(NARROW_CHUNK)
            .all(|(&(a, b), p)| (a, b) == (p.a, p.b) && narrow.keeps(a, b, p.found));
    if !same {
        return false;
    }
    contacts.turn_kept(now);
    true
}
