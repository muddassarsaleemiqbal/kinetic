//! The edits of a step done side by side, those of bodies that stand apart (`docs/decisions.md` §1279).
//!
//! In a step the edits come by patch, then body, and each meets the ground as those before it left it. An edit reaches no further than
//! [`CHANGE_REACH`] cells from those it names, though. So the bodies are put together whose edits could meet, and each such party does its own in their
//! order on its own patches: the ground comes out the same to the last tick.

use kn_terrain_soil::Ledger;
use kn_terrain_world::{CellPos, Plot, least};
use kn_units::Seconds;
use rayon::prelude::*;

use super::apply::Hands;
use super::run::{Commit, Edit, Terrain};

#[cfg(doc)]
use kn_terrain_world::CHANGE_REACH;

/// The fewest edits worth parting. One takes a microsecond or two, and lending a party its ground and taking it back some four.
const MANY: usize = 200;

/// About how long an edit takes, µs.
const EACH: usize = 2;

/// About how many edits' cells are read in one.
const READ: usize = 50;

impl Edit {
    /// The first and the last cell, east and south, of those it names; none for what only the air holds.
    pub(super) fn names(&self) -> Option<[CellPos; 2]> {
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
pub(super) fn round([first, last]: [CellPos; 2], [from, to]: [CellPos; 2]) -> [CellPos; 2] {
    [CellPos::new(first.x.min(from.x), first.z.min(from.z)), CellPos::new(last.x.max(to.x), last.z.max(to.z))]
}

/// What one party does: its lists of edits.
type Share = Vec<Vec<Commit>>;

impl Terrain {
    /// Does the commits of `told` as their turns come, however they lie.
    pub(super) fn change(&mut self, told: Vec<Vec<Commit>>, dt: Seconds) {
        let all = told.iter().map(Vec::len).sum::<usize>();
        let left = if all < MANY || rayon::current_num_threads() < 2 { Err(told) } else { self.change_apart(told, dt) };
        if let Err(told) = left {
            self.in_turn(told.into_iter().flatten().collect(), dt);
        }
    }

    /// Does `commits` one after another, as their turns come.
    fn in_turn(&mut self, mut commits: Vec<Commit>, dt: Seconds) {
        commits.sort_by_cached_key(Commit::turn);
        let mut hands = Hands { world: &mut self.world, cut: &mut self.cut };
        for commit in commits {
            hands.apply(commit, dt);
        }
    }

    /// Does the lists of `told` a party at a time, side by side; gives them back where they are all one party's, or some of their ground is put away.
    fn change_apart(&mut self, told: Vec<Vec<Commit>>, dt: Seconds) -> Result<(), Vec<Vec<Commit>>> {
        let all = told.iter().map(Vec::len).sum::<usize>();
        let reach = |list: &Vec<Commit>| list.iter().filter_map(|c| c.edit.names()).reduce(round);
        let least = least(told.len(), all.checked_div(told.len()).unwrap_or(0).div_ceil(READ));
        let reaches: Vec<Option<[CellPos; 2]>> = told.par_iter().with_min_len(least).map(reach).collect();
        let heads = parties(&reaches);
        // The parties in the order of their first lists, each with its place among them.
        let mut first = heads.clone();
        first.sort_unstable();
        first.dedup();
        if first.len() < 2 {
            return Err(told);
        }
        let mut shares: Vec<(Vec<Plot>, Share)> = first.iter().map(|_| Default::default()).collect();
        for ((list, reach), head) in told.into_iter().zip(reaches).zip(heads) {
            if let Some((plots, lists)) = first.binary_search(&head).ok().and_then(|n| shares.get_mut(n)) {
                plots.extend(reach.map(|[from, to]| Plot::reached(from, to)));
                lists.push(list);
            }
        }
        let each = EACH * all / shares.len().max(1);
        let done = self.world.apart(&mut shares, each, |world, lists| {
            // What flies is nobody's ground: it goes afterwards, in its own order.
            let (mut edits, air): (Vec<Commit>, Vec<Commit>) =
                lists.into_iter().flatten().partition(|c| c.edit.on_ground());
            edits.sort_by_cached_key(Commit::turn);
            let mut cut = Vec::new();
            let mut hands = Hands { world, cut: &mut cut };
            for commit in edits {
                hands.apply(commit, dt);
            }
            (air, cut)
        });
        // Some of the ground is put away: one after another.
        let Some(done) = done else { return Err(shares.into_iter().flat_map(|(_, lists)| lists).collect()) };
        let mut flies = Vec::new();
        for (air, cut) in done {
            flies.extend(air);
            for (body, mut soil) in cut {
                self.keep(body, &mut soil);
            }
        }
        self.in_turn(flies, dt);
        Ok(())
    }

    /// Puts `soil` with what `body` has cut.
    fn keep(&mut self, body: u32, soil: &mut Ledger) {
        match self.cut.binary_search_by_key(&body, |(b, _)| *b) {
            Ok(at) => {
                if let Some((_, held)) = self.cut.get_mut(at) {
                    let _ = held.absorb(soil);
                }
            }
            Err(at) => self.cut.insert(at, (body, *soil)),
        }
    }
}

/// `commits` as one list for each body, in the order the bodies first come.
pub(super) fn by_body(commits: Vec<Commit>) -> Vec<Vec<Commit>> {
    let mut out: Vec<Vec<Commit>> = Vec::new();
    let mut places: Vec<(u32, usize)> = Vec::new();
    // A body's edits mostly come one after another.
    let mut last: Option<(u32, usize)> = None;
    for commit in commits {
        let place = match last.filter(|l| l.0 == commit.body) {
            Some((_, place)) => place,
            None => match places.binary_search_by_key(&commit.body, |p| p.0) {
                Ok(n) => places.get(n).map_or(0, |p| p.1),
                Err(n) => {
                    places.insert(n, (commit.body, out.len()));
                    out.push(Vec::new());
                    out.len() - 1
                }
            },
        };
        last = Some((commit.body, place));
        if let Some(list) = out.get_mut(place) {
            list.push(commit);
        }
    }
    out
}

/// The party that each list of edits is in, by the number of its first list, `reaches` the cells each names: any two whose edits could meet are in one.
fn parties(reaches: &[Option<[CellPos; 2]>]) -> Vec<usize> {
    let plots: Vec<Option<Plot>> = reaches.iter().map(|r| r.map(|[from, to]| Plot::reached(from, to))).collect();
    // From west to east, each against those that still reach as far as it begins.
    let mut order: Vec<(usize, &Plot)> = plots.iter().enumerate().filter_map(|(n, p)| Some((n, p.as_ref()?))).collect();
    order.sort_by_key(|(_, plot)| plot.across());
    let mut party: Vec<usize> = (0..plots.len()).collect();
    let mut open: Vec<(usize, &Plot)> = Vec::new();
    for (n, plot) in order {
        open.retain(|(_, o)| o.across()[1] >= plot.across()[0]);
        for &(o, _) in open.iter().filter(|(_, o)| o.meets(plot)) {
            let (a, b) = (head(&party, o), head(&party, n));
            if let Some(slot) = party.get_mut(a.max(b)) {
                *slot = a.min(b);
            }
        }
        open.push((n, plot));
    }
    (0..party.len()).map(|n| head(&party, n)).collect()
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
