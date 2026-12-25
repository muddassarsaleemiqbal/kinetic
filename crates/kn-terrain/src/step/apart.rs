//! The edits of a step done side by side, those of bodies that stand apart (`docs/decisions.md` §1279).
//!
//! In a step the edits come by patch, then body, and each meets the ground as those before it left it. An edit reaches no further than
//! [`CHANGE_REACH`] cells from those it names, though. So the bodies are put together whose edits could meet, and each such party does its own in their
//! order on its own patches: the ground comes out the same to the last tick.

use kn_terrain_soil::Ledger;
use kn_terrain_world::{CellPos, Plot};
use kn_units::Seconds;

use super::apply::Hands;
use super::run::{Commit, Edit, Terrain};

#[cfg(doc)]
use kn_terrain_world::CHANGE_REACH;

/// The fewest edits worth parting. One takes a microsecond or two, and lending a party its ground and taking it back some four.
const MANY: usize = 200;

/// About how long an edit takes, µs.
const EACH: usize = 2;

impl Edit {
    /// The first and the last cell, east and south, of those it names; none for what only the air holds.
    fn names(&self) -> Option<[CellPos; 2]> {
        let more: &[CellPos] = match self {
            _ if !self.on_ground() => return None,
            Self::Shift { to, .. } | Self::Dig { to, .. } | Self::Clear { to, .. } => &[*to],
            Self::Press { berms, .. } => berms,
            _ => &[],
        };
        Some(more.iter().fold([self.cell(); 2], |both, &cell| round(both, [cell; 2])))
    }

    /// Whether it changes the ground, and not only what flies.
    const fn on_ground(&self) -> bool {
        !matches!(self, Self::Launch { .. } | Self::Catch { .. })
    }
}

/// The first and the last cell of two rectangles taken together.
fn round([first, last]: [CellPos; 2], [from, to]: [CellPos; 2]) -> [CellPos; 2] {
    [CellPos::new(first.x.min(from.x), first.z.min(from.z)), CellPos::new(last.x.max(to.x), last.z.max(to.z))]
}

/// A body's edits as they are sorted into parties: the body, the ground they reach, and the party they are in, by the number of its first body.
struct Reach {
    body: u32,
    cells: [CellPos; 2],
    party: usize,
}

/// One party's work: its edits in order, and what its bodies have cut before.
type Share = (Vec<Commit>, Vec<(u32, Ledger)>);

impl Terrain {
    /// Does `commits` as their turns come, however they lie.
    pub(super) fn change(&mut self, commits: Vec<Commit>, dt: Seconds) {
        let mut commits = if commits.len() < MANY || rayon::current_num_threads() < 2 {
            commits
        } else {
            match self.change_apart(commits, dt) {
                Ok(()) => return,
                Err(left) => left,
            }
        };
        commits.sort_by_cached_key(Commit::turn);
        let mut hands = Hands { world: &mut self.world, cut: &mut self.cut };
        for commit in commits {
            hands.apply(commit, dt);
        }
    }

    /// Does `commits` a party of bodies at a time, side by side; gives them back where they are all one party's, or some of their ground is put away.
    fn change_apart(&mut self, commits: Vec<Commit>, dt: Seconds) -> Result<(), Vec<Commit>> {
        let bodies = parties(&commits);
        // The parties in the order of their first bodies, each with its place in the list.
        let mut first: Vec<usize> = bodies.iter().map(|r| r.party).collect();
        first.sort_unstable();
        first.dedup();
        if first.len() < 2 {
            return Err(commits);
        }
        // Each body's party's place, in the bodies' order.
        let places: Vec<(u32, usize)> =
            bodies.iter().filter_map(|r| Some((r.body, first.binary_search(&r.party).ok()?))).collect();
        let of = |body: u32| places.binary_search_by_key(&body, |p| p.0).ok().and_then(|n| places.get(n)).map(|p| p.1);
        let mut shares: Vec<(Vec<Plot>, Share)> = first.iter().map(|_| Default::default()).collect();
        for (r, &(_, place)) in bodies.iter().zip(&places) {
            if let Some((plots, _)) = shares.get_mut(place) {
                let [from, to] = r.cells;
                plots.push(Plot::reached(from, to));
            }
        }
        let each = EACH * commits.len() / shares.len().max(1);
        // What flies is nobody's ground: it goes first, in its own order.
        let mut air = Vec::new();
        // A body's edits mostly come one after another.
        let mut last: Option<(u32, Option<usize>)> = None;
        for commit in commits {
            let place = match last {
                Some((body, place)) if body == commit.body => place,
                _ => last.insert((commit.body, of(commit.body))).1,
            };
            match place.filter(|_| commit.edit.on_ground()) {
                Some(n) => {
                    if let Some((_, (edits, _))) = shares.get_mut(n) {
                        edits.push(commit);
                    }
                }
                None => air.push(commit),
            }
        }
        for held in core::mem::take(&mut self.cut) {
            match of(held.0).and_then(|n| shares.get_mut(n)) {
                Some((_, (_, cut))) => cut.push(held),
                None => self.cut.push(held),
            }
        }
        air.sort_by_cached_key(Commit::turn);
        let done = self.world.apart(&mut shares, each, |world, (mut edits, mut cut)| {
            edits.sort_by_cached_key(Commit::turn);
            let mut hands = Hands { world, cut: &mut cut };
            for commit in edits {
                hands.apply(commit, dt);
            }
            cut
        });
        let mut hands = Hands { world: &mut self.world, cut: &mut self.cut };
        for commit in air {
            hands.apply(commit, dt);
        }
        match done {
            Some(cut) => self.cut.extend(cut.into_iter().flatten()),
            None => {
                // Some of the ground is put away: one after another.
                let mut all = Vec::new();
                for (_, (edits, cut)) in shares {
                    all.extend(edits);
                    self.cut.extend(cut);
                }
                self.cut.sort_unstable_by_key(|(body, _)| *body);
                return Err(all);
            }
        }
        self.cut.sort_unstable_by_key(|(body, _)| *body);
        Ok(())
    }
}

/// The bodies that change the ground with `commits`, by number, each with the party it is in: any two whose edits could meet are in one.
fn parties(commits: &[Commit]) -> Vec<Reach> {
    let mut bodies: Vec<Reach> = Vec::new();
    // The last body met and its place: its edits mostly come one after another.
    let mut last = 0;
    for commit in commits {
        let Some(cells) = commit.edit.names() else { continue };
        if let Some(r) = bodies.get_mut(last).filter(|r| r.body == commit.body) {
            r.cells = round(r.cells, cells);
            continue;
        }
        let found = bodies.binary_search_by_key(&commit.body, |r| r.body);
        last = found.unwrap_or_else(|n| n);
        match found {
            Ok(n) => {
                if let Some(r) = bodies.get_mut(n) {
                    r.cells = round(r.cells, cells);
                }
            }
            Err(n) => bodies.insert(n, Reach { body: commit.body, cells, party: 0 }),
        }
    }
    let plots: Vec<Plot> = bodies.iter().map(|r| Plot::reached(r.cells[0], r.cells[1])).collect();
    // From west to east, each against those that still reach as far as it begins.
    let mut order: Vec<usize> = (0..plots.len()).collect();
    order.sort_by_key(|&n| plots.get(n).map(Plot::across));
    let mut party: Vec<usize> = (0..plots.len()).collect();
    let mut open: Vec<usize> = Vec::new();
    for n in order {
        let Some(plot) = plots.get(n) else { continue };
        open.retain(|&o| plots.get(o).is_some_and(|p| p.across()[1] >= plot.across()[0]));
        for &o in &open {
            if plots.get(o).is_some_and(|p| p.meets(plot)) {
                let (a, b) = (head(&party, o), head(&party, n));
                if let Some(slot) = party.get_mut(a.max(b)) {
                    *slot = a.min(b);
                }
            }
        }
        open.push(n);
    }
    for (n, r) in bodies.iter_mut().enumerate() {
        r.party = head(&party, n);
    }
    bodies
}

/// The first of the party that `n` is in.
fn head(party: &[usize], mut n: usize) -> usize {
    while let Some(&up) = party.get(n).filter(|&&up| up != n) {
        n = up;
    }
    n
}

#[cfg(test)]
mod tests;
