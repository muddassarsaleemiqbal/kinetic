//! The compliance that a block's compliant couplings put across their rows.
//!
//! A manifold with ten cylinders and a pump on it is one coupling of twenty-two rows, each of which meets the twenty-one others: 32 such on
//! two pump shafts are 14,784 places in one block's matrix. Written down one by one and sorted in again they cost a pass 5 of its 15 million instructions;
//! read off the couplings' own admittances row by row, a third of one (decisions §1601).

use kn_articulation::CouplingEntry;

use super::Block;
use crate::rows::{Kind, Owner, Row};

/// A block's compliant rows: their places in it, marked soft for its dense solves, and what they give one another off the diagonal.
#[derive(Default)]
pub(super) struct Across<'c> {
    /// The places of its soft rows.
    pub(super) soft: Vec<usize>,
    groups: Vec<Group<'c>>,
    /// Each of the block's rows' group and its place in the coupling; none for a row of no coupling, and no list where the block has none.
    of: Vec<Option<(usize, usize)>>,
    /// The substep's length, s.
    h: f64,
}

/// One coupling's rows in the block.
struct Group<'c> {
    /// Its admittance, row-major, `side` rows by as many.
    admittance: &'c [f64],
    side: usize,
    /// Its rows, by their places in the block, each with its place in the coupling.
    rows: Vec<(usize, usize)>,
}

impl<'c> Across<'c> {
    /// Block `block`'s, of `rows`: each pair of rows of one of `couplings` takes the coupling's admittance between them over the substep `h`
    /// (`kn-articulation`, `Compliant`).
    pub(super) fn of(couplings: &'c [CouplingEntry], rows: &[Row], block: &Block, h: f64) -> Self {
        let mut out = Self { h, ..Self::default() };
        if h <= 0.0 {
            return out;
        }
        // Each coupling met, by its index, with its group; a coupling with no compliance of its own has none.
        let mut met: Vec<(usize, Option<usize>)> = Vec::new();
        for (k, &r) in block.rows.iter().enumerate() {
            let Some((Kind::Compliant { row: t, .. }, Owner::Coupling(ci))) =
                rows.get(r).map(|row| (row.kind, row.owner))
            else {
                continue;
            };
            out.soft.push(k);
            let at = met.partition_point(|m| m.0 < ci);
            if met.get(at).is_none_or(|m| m.0 != ci) {
                let compliant = couplings.get(ci).and_then(|c| c.compliant.as_deref());
                met.insert(at, (ci, compliant.map(|_| out.groups.len())));
                out.groups.extend(compliant.map(|c| Group {
                    admittance: &c.admittance,
                    side: c.rows.len(),
                    rows: Vec::with_capacity(c.rows.len()),
                }));
            }
            let Some(g) = met.get(at).and_then(|m| m.1) else { continue };
            if let Some(group) = out.groups.get_mut(g) {
                group.rows.push((k, t));
            }
            if out.of.is_empty() {
                out.of.resize(block.rows.len(), None);
            }
            if let Some(slot) = out.of.get_mut(k) {
                *slot = Some((g, t));
            }
        }
        out
    }

    /// Whether any row has something of another's.
    pub(super) fn any(&self) -> bool {
        self.groups.iter().any(|g| g.rows.len() > 1)
    }

    /// What the row at place `k` has of the others of its coupling: their places, in order, and values.
    pub(super) fn row(&self, k: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let (group, t) = self.of.get(k).copied().flatten().map_or((None, 0), |(g, t)| (self.groups.get(g), t));
        let others = group.map_or(&[][..], |g| g.rows.as_slice()).iter().filter(move |o| o.0 != k);
        others.map(move |&(l, s)| {
            let at = group.and_then(|g| g.admittance.get(t * g.side + s));
            (l, at.copied().unwrap_or(0.0) / self.h)
        })
    }

    /// Adds to `key` all that these come from: what tells a matrix with them from one with others.
    pub(super) fn tell(&self, key: &mut Vec<f64>) {
        for group in &self.groups {
            key.extend_from_slice(group.admittance);
        }
        if self.any() {
            key.push(self.h);
        }
    }
}
