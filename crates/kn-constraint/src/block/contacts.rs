//! The matrix of a part's contact rows, and of the joint rows beside them, by the bodies they stand on.
//!
//! Four points of a sole are twelve rows on one link, and all that link has to say of an impulse is six numbers. So where the
//! contacts are more than the bodies they stand on have freedoms, the response is found for the six unit impulses of each
//! body, `Ŵ`, and a row's is what its own direction makes of them: `W = C Ŵ Cᵀ`, `C` the rows' directions (the operational-space
//! inverse inertia of the bodies touched: Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 11.1). `Ŵ` is found by
//! its halves, as `halves.rs` finds a block's, the six impulses of a body walked in together.

mod feet;

use kn_body::Sv;
use kn_math::DVec3;

use super::Block;
use super::path::assemble;
use crate::part::Part;
use crate::rows::{Row, Side, row_trees};
use crate::solve::near::onto::{EMPTY, Onto, Square};
use feet::Feet;

/// The bodies the contact rows stand on, or none where it is not worth it: a contact on a joint's own coordinates, or fewer rows
/// than those bodies have freedoms.
fn bodies(part: &Part<'_>, contacts: &[Row]) -> Option<Vec<(usize, usize)>> {
    touched(part, contacts).filter(|on| !on.is_empty() && 6 * on.len() < contacts.len())
}

/// The bodies the contact rows stand on; none for a contact on a joint's own coordinates.
fn touched(part: &Part<'_>, contacts: &[Row]) -> Option<Vec<(usize, usize)>> {
    let mut on: Vec<(usize, usize)> = Vec::with_capacity(4);
    for side in contacts.iter().flat_map(|r| &r.sides) {
        match *side {
            // Its neighbour's, most often.
            Side::Body { tree, link, .. } if on.last() == Some(&(tree, link)) => {}
            Side::Body { tree, link, .. } if part.trees.slot(tree).is_some() && !on.contains(&(tree, link)) => {
                on.push((tree, link));
            }
            Side::Dof { .. } => return None,
            _ => {}
        }
    }
    Some(on)
}

/// A spatial vector's numbers.
fn six(v: Sv) -> [f64; 6] {
    [v.ang.x, v.ang.y, v.ang.z, v.lin.x, v.lin.y, v.lin.z]
}

/// The unit impulses at a body, as rows.
fn units((tree, link): (usize, usize)) -> [[Side; 3]; 6] {
    let axes = [DVec3::X, DVec3::Y, DVec3::Z];
    let row = |j: Sv| [Side::Body { tree, link, j, body: 0 }, Side::Still, Side::Still];
    let [x, y, z] = axes.map(|e| row(Sv::new(e, DVec3::ZERO)));
    let [u, v, w] = axes.map(|e| row(Sv::new(DVec3::ZERO, e)));
    [x, y, z, u, v, w]
}

/// The product of two spatial vectors' numbers.
fn dot(a: &[f64; 6], b: &[f64; 6]) -> f64 {
    let ([a, b, c, d, e, f], [u, v, w, x, y, z]) = (a, b);
    (a * u + b * v) + (c * w + d * x) + (e * y + f * z)
}

/// Adds `Σ jₖ wₖ` to `to`.
fn add_by(to: &mut [f64; 6], w: [&[f64; 6]; 6], j: &[f64; 6]) {
    let ([a, b, c, d, e, f], [u, v, w, x, y, z]) = (w, j);
    for ((((((to, a), b), c), d), e), f) in to.iter_mut().zip(a).zip(b).zip(c).zip(d).zip(e).zip(f) {
        *to += (a * u + b * v) + (c * w + d * x) + (e * y + f * z);
    }
}

/// Contact rows by the bodies they stand on: each one's direction on the first of its bodies, the runs of rows on one body,
/// and the few that stand on two.
struct Ways {
    j: Vec<[f64; 6]>,
    /// A body's place, and the rows on it that follow one another: from, to.
    runs: Vec<(usize, usize, usize)>,
    /// A row, its other body's place, and its direction there.
    others: Vec<(usize, usize, [f64; 6])>,
}

impl Ways {
    fn new(contacts: &[Row], on: &[(usize, usize)]) -> Self {
        let mut out = Self { j: Vec::with_capacity(contacts.len()), runs: Vec::new(), others: Vec::new() };
        for (r, row) in contacts.iter().enumerate() {
            let mut own = None;
            for side in &row.sides {
                let Side::Body { tree, link, j, .. } = *side else { continue };
                let last = out.runs.last().map(|run| run.0).filter(|&at| on.get(at) == Some(&(tree, link)));
                let Some(at) = last.or_else(|| on.iter().position(|&b| b == (tree, link))) else { continue };
                if own.is_none() {
                    own = Some((at, six(j)));
                } else {
                    out.others.push((r, at, six(j)));
                }
            }
            let (at, j) = own.unwrap_or((0, [0.0; 6]));
            out.j.push(j);
            match out.runs.last_mut().filter(|run| run.0 == at) {
                Some(run) => run.2 = r + 1,
                None => out.runs.push((at, r, r + 1)),
            }
        }
        out
    }

    /// The rows' matrix `C Ŵ Cᵀ`, `among` what a unit impulse of each body gives each, a body's row of blocks at a time. The lower
    /// triangle is found and the upper is its mirror.
    fn matrix(&self, among: &[Square], bodies: usize) -> Vec<f64> {
        let n = self.j.len();
        let mut own = vec![0.0; n * n];
        let mut gives = vec![[0.0; 6]; bodies];
        let give = |gives: &mut [[f64; 6]], at: usize, j: &[f64; 6]| {
            let from = among.get(at * bodies..(at + 1) * bodies).unwrap_or(&[]);
            for (to, square) in gives.iter_mut().zip(from) {
                add_by(to, square.each_ref(), j);
            }
        };
        for &(at, from, to) in &self.runs {
            for c in from..to {
                gives.fill([0.0; 6]);
                give(&mut gives, at, self.j.get(c).unwrap_or(&[0.0; 6]));
                for (_, at, j) in self.others.iter().filter(|o| o.0 == c) {
                    give(&mut gives, *at, j);
                }
                let (above, line) = own.split_at_mut(c * n);
                let Some(line) = line.get_mut(..=c) else { continue };
                for &(b, start, end) in self.runs.iter().take_while(|run| run.1 <= c) {
                    let Some(by) = gives.get(b) else { continue };
                    let end = end.min(c + 1);
                    let (Some(slots), Some(j)) = (line.get_mut(start..end), self.j.get(start..end)) else { continue };
                    for (slot, j) in slots.iter_mut().zip(j) {
                        *slot = dot(by, j);
                    }
                }
                for (d, b, j) in self.others.iter().take_while(|o| o.0 <= c) {
                    if let (Some(slot), Some(by)) = (line.get_mut(*d), gives.get(*b)) {
                        *slot += dot(by, j);
                    }
                }
                for (row, v) in above.chunks_exact_mut(n).zip(line.iter()) {
                    if let Some(slot) = row.get_mut(c) {
                        *slot = *v;
                    }
                }
            }
        }
        own
    }

    /// What row `c`'s unit impulse gives a row whose answers to the bodies' are `theirs`.
    fn across(&self, c: usize, at: usize, theirs: &[[f64; 6]]) -> f64 {
        let own = theirs.get(at).zip(self.j.get(c)).map_or(0.0, |(w, j)| dot(w, j));
        let others = self.others.iter().filter(|o| o.0 == c);
        own + others.filter_map(|(_, at, j)| Some(dot(theirs.get(*at)?, j))).sum::<f64>()
    }
}

impl Part<'_> {
    /// The contact rows of `rows` from `first` on and the rows `held` with them as one block without a matrix, the contacts first, and
    /// how they stand on the few coordinates they act on; none for a contact on a joint's own.
    pub(crate) fn contacts_onto(&self, rows: &[Row], first: usize, held: &[usize]) -> Option<(Block, Onto)> {
        let contacts = rows.get(first..).unwrap_or(&[]);
        let mut on = touched(self, contacts)?;
        // Those of a tree together: its rows go to no other tree's coordinates (`onto.rs`).
        on.sort_by_key(|on| on.0);
        let of = |spans| Block {
            rows: (first..rows.len()).chain(held.iter().copied()).collect(),
            spans,
            ..Block::default()
        };
        let beside: Vec<&Row> = held.iter().filter_map(|&r| rows.get(r)).collect();
        if let Some(feet) = Feet::beside(self, &beside, &on) {
            let onto = Onto::new(contacts, &on, held.len(), feet.among());
            return Some((of(feet.spans), onto));
        }
        let units: Vec<[Side; 3]> = on.iter().flat_map(|&b| units(b)).collect();
        let n = held.len() + units.len();
        let sides = |k: usize| match k.checked_sub(held.len()) {
            None => held.get(k).and_then(|&r| rows.get(r)).map(|r| &r.sides),
            Some(k) => units.get(k),
        };
        let of_held = held.iter().filter_map(|&r| rows.get(r)).flat_map(|r| row_trees(r).into_iter().flatten());
        let mut trees: Vec<usize> = on.iter().map(|b| b.0).chain(of_held).collect();
        trees.sort_unstable();
        trees.dedup();
        let mut w = vec![0.0; n * n];
        let mut spans = Vec::new();
        for tree in trees {
            if let Some(t) = self.trees.get(tree) {
                spans.push((tree, assemble(t, tree, sides, (n, 0), &mut w)));
            }
        }
        // By sixes, the bodies' first and then the held rows' own, what is left of their last standing idle.
        let sixes = on.len() + held.len().div_ceil(6);
        let place = |k: usize| if k < held.len() { k + units.len() } else { k - held.len() };
        let mut squares = vec![EMPTY; sixes * sixes];
        for (r, line) in w.chunks_exact(n.max(1)).enumerate() {
            for (c, x) in line.iter().enumerate() {
                let (r, c) = (place(r), place(c));
                let slot = squares.get_mut(r / 6 * sixes + c / 6).and_then(|s| s.get_mut(r % 6)?.get_mut(c % 6));
                if let Some(slot) = slot {
                    *slot = *x;
                }
            }
        }
        Some((of(spans), Onto::new(contacts, &on, held.len(), squares)))
    }

    /// The contact rows of `rows` from `first` on and the rows `beside` them as one block, the contacts first.
    pub(crate) fn contacts_and(&self, rows: &[Row], first: usize, beside: &[usize]) -> Block {
        let (mut block, across, between) = self.contacts_beside(rows, first, (beside, true));
        let (contacts, others) = (block.rows.len(), beside.len());
        let n = contacts + others;
        let mut a = Vec::with_capacity(n * n);
        for c in 0..contacts {
            a.extend_from_slice(block.a.get(c * contacts..(c + 1) * contacts).unwrap_or(&[]));
            a.extend_from_slice(across.get(c * others..(c + 1) * others).unwrap_or(&[]));
        }
        for r in 0..others {
            a.extend(across.iter().skip(r).step_by(others));
            a.extend_from_slice(between.get(r * others..(r + 1) * others).unwrap_or(&[]));
        }
        block.a = a;
        block.rows.extend_from_slice(beside);
        block
    }

    /// The contact rows of `rows` from `first` on as a block, and what a unit impulse along each gives each row of `beside`, a
    /// contact at a time. With `between`, what each row of `beside` gives the others too.
    pub(crate) fn contacts_beside(
        &self,
        rows: &[Row],
        first: usize,
        (beside, between): (&[usize], bool),
    ) -> (Block, Vec<f64>, Vec<f64>) {
        let from = beside.len();
        let contacts = rows.get(first..).unwrap_or(&[]);
        let on = bodies(self, contacts);
        let of = |a, spans| Block { rows: (first..rows.len()).collect(), a, spans, ..Block::default() };
        if let Some(on) = on.as_ref().filter(|_| from == 0)
            && let Some(feet) = Feet::new(self, on)
        {
            let own = Ways::new(contacts, on).matrix(&feet.among(), on.len());
            return (of(own, feet.spans), Vec::new(), Vec::new());
        }
        let units: Vec<[Side; 3]> = on.iter().flatten().flat_map(|&b| units(b)).collect();
        let n = from + if on.is_some() { units.len() } else { contacts.len() };
        let sides = |k: usize| match k.checked_sub(from) {
            None => beside.get(k).and_then(|&r| rows.get(r)).map(|r| &r.sides),
            Some(k) if on.is_some() => units.get(k),
            Some(k) => contacts.get(k).map(|r| &r.sides),
        };
        let walked = if between { 0 } else { from };
        let mut trees: Vec<usize> = beside
            .iter()
            .filter(|_| between)
            .filter_map(|&r| rows.get(r))
            .chain(contacts)
            .flat_map(|r| row_trees(r).into_iter().flatten())
            .collect();
        trees.sort_unstable();
        trees.dedup();
        let mut a = vec![0.0; n * n];
        let mut spans = Vec::new();
        for tree in trees.into_iter().filter(|&tree| self.trees.slot(tree).is_some()) {
            if let Some(t) = self.trees.get(tree) {
                spans.push((tree, assemble(t, tree, sides, (n, walked), &mut a)));
            }
        }
        let row = |r: usize| a.get(r * n..(r + 1) * n).unwrap_or(&[]);
        let among =
            if between { (0..from).flat_map(|r| row(r).iter().take(from)).copied().collect() } else { Vec::new() };
        let Some(on) = &on else {
            // The columns of what stands beside are not walked unless asked for: a contact's stands in the others' rows.
            let mut across = vec![0.0; from * contacts.len()];
            for r in 0..from {
                for (to, v) in across.iter_mut().skip(r).step_by(from).zip(row(r).iter().skip(from)) {
                    *to = *v;
                }
            }
            let own = (from..n).flat_map(|r| row(r).iter().skip(from)).copied().collect();
            return (of(own, spans), across, among);
        };
        // What a unit impulse of each body gives the bodies, and what stands beside, whose rows have the bodies' columns whether
        // or not the bodies' have theirs.
        let sixes = |r: usize| row(r).get(from..).unwrap_or(&[]).as_chunks::<6>().0;
        let mut given = vec![EMPTY; on.len() * on.len()];
        for (at, square) in given.iter_mut().enumerate() {
            let (a, b) = (at / on.len(), at % on.len());
            for (k, slot) in square.iter_mut().enumerate() {
                *slot = sixes(from + 6 * a + k).get(b).copied().unwrap_or_default();
            }
        }
        let ways = Ways::new(contacts, on);
        let own = ways.matrix(&given, on.len());
        let mut across = Vec::with_capacity(contacts.len() * from);
        for &(at, start, end) in &ways.runs {
            for c in start..end {
                across.extend((0..from).map(|r| ways.across(c, at, sixes(r))));
            }
        }
        (of(own, spans), across, among)
    }
}
