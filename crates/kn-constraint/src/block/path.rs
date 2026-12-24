//! A block's matrix assembled over its own links (spike `blocks`, decisions §34): each column's impulse response
//! found in a scratch of the block's own, over the links on its rows' paths to the root alone, sorted by index, the
//! trees left untouched, so independent blocks are built side by side; and every row's velocity term read in one
//! outward pass over those paths.
//!
//! The response is the impulse response of `kn-articulation`'s `sparse.rs` (Mirtich, *Impulse-based Dynamic
//! Simulation of Rigid Body Systems*, 1996, chapter 4; Featherstone, *Rigid Body Dynamics Algorithms*, 2008,
//! sections 7.3 and 10.2), with the same operations in the same order: inward from the leaves, skipping a link no
//! impulse reached, then outward over every link of the paths (the root moves, so a quiet branch still moves). A
//! column whose only term is the previous column's joint direction, or its negation (a slider's stop and its seal
//! friction), is that column's response or its negation exactly, and is copied.

use kn_articulation::{Parent, Tree, u_mul, ut};
use kn_body::Sv;
use kn_math::DVec3;
use rayon::prelude::*;

use super::halves::Halves;
use super::{Block, Reduced, Terms};
use crate::part::Part;
use crate::rows::{Row, Side, row_trees};

/// What a row's pivot is measured against in a block of rows on joints' coordinates alone, over the row's own diagonal.
///
/// Rows that act on bodies are told apart to a milliradian (`dense.rs`, `DEPENDENT`), since that is how well their
/// directions are known. A joint's stop, its friction and a gear are known to the last digit: two of them are the same
/// row, and then all that [`super::REGULARISE`] leaves is `1e-10`, or they are not, however light the part between them. A
/// 60 kg member on a pin of 6.7e-6 kg·m² leaves a millionth of its stop's diagonal beside the pin's own stop, and that stop
/// was left out as the pin's again: the member turned 0.37 rad past it, and was thrown back with 1.5 MJ (decisions
/// §1357). This puts the line at `1e-9`, between the two.
const ALONE: f64 = 1e-3;

/// A link's scratch for one column's response: its articulated impulse and joint-space impulse inward, its velocity
/// and rate change outward, and whether an impulse reached it.
#[derive(Clone, Copy, Default)]
struct Work {
    sp: Sv,
    su: DVec3,
    /// A bushing's slide's joint-space term (`kn-articulation`, `slide.rs`).
    su_slide: DVec3,
    dv: Sv,
    dq: DVec3,
    dirty: bool,
}

/// A row's term on a tree: a body side's direction on its link, or a joint's own coordinates (each by the link's
/// place in the paths).
#[derive(Clone, Copy)]
pub(super) enum Term {
    Body(usize, Sv),
    Joint(usize, DVec3),
}

/// One tree's part of a block's matrix, over the rows that act on it: their places in the block, in order.
struct TreePart {
    places: Vec<usize>,
    a: Vec<f64>,
}

/// Rows of a large block to a task as their entries are gathered.
const ROW_CHUNK: usize = 64;

impl Part<'_> {
    /// Tree `tree`'s part of the block of rows `members`, of which those at `places` act on it, and the block's paths on the
    /// tree.
    fn tree_part(
        &self,
        rows: &[Row],
        (members, places): (&[usize], Vec<usize>),
        tree: usize,
    ) -> (TreePart, Option<Vec<usize>>) {
        let own: Vec<usize> = places.iter().filter_map(|&k| members.get(k)).copied().collect();
        let mut a = vec![0.0; own.len() * own.len()];
        let on = self.trees.get(tree).filter(|_| self.trees.slot(tree).is_some());
        let span = on.map(|t| assemble(t, tree, rows, (&own, 0), &mut a));
        (TreePart { places, a }, span)
    }

    /// Each group of rows as a block, its matrix assembled over its own links and its equality rows factorised: the
    /// groups side by side, each in its own scratch, in their order.
    pub(super) fn prepare_all(&self, rows: &[Row], groups: Vec<Vec<usize>>) -> Vec<Block> {
        // A task a block: the blocks differ in size by six times (scene A's 6 to 37 rows), and split in halves the
        // largest went with its neighbours to one thread (spike `achain`).
        groups
            .into_par_iter()
            .with_max_len(1)
            .map(|g| kn_body::profile::phase("blk.matrix", || self.immutable_matrix(rows, g)))
            .collect()
    }

    /// A block's `A` (see the module documentation), each column's contributions added tree by tree in its row's
    /// order of trees, as the trees' own responses add them.
    pub(crate) fn immutable_matrix(&self, rows: &[Row], members: Vec<usize>) -> Block {
        let n = members.len();
        let listed: Vec<usize> =
            members.iter().filter_map(|&r| rows.get(r)).flat_map(|r| row_trees(r).into_iter().flatten()).collect();
        let mixed = listed.iter().any(|t| Some(t) != listed.first());
        let mut trees = listed;
        trees.sort_unstable();
        trees.dedup();
        let mut spans = Vec::new();
        let mut entries: Vec<super::sparse::Entries> = Vec::new();
        // A large block that nothing reads whole has its entries alone: a train of forty wagons is 2,449 rows with 61 entries
        // each, and its matrix was 48 MB of noughts asked of the system every substep, cleared, written across and given back.
        let large = mixed && n >= super::sparse::LARGE;
        let whole = !large || Reduced::may(rows, &members);
        let mut a = vec![0.0; if whole { n * n } else { 0 }];
        if mixed {
            // A column's sum over its trees, in its row's order of them: each tree's part apart, over the rows that act on it
            // alone, then added. A part as large as the block for every tree was gigabytes of zeros a substep where one shaft's
            // pumps join a hundred cylinders (decisions §1289).
            let mut acting: Vec<Vec<usize>> = vec![Vec::new(); trees.len()];
            for (k, row) in members.iter().enumerate().filter_map(|(k, &r)| rows.get(r).map(|row| (k, row))) {
                for tree in row_trees(row).into_iter().flatten() {
                    let on = trees.binary_search(&tree).ok().and_then(|t| acting.get_mut(t));
                    if let Some(places) = on.filter(|places| places.last() != Some(&k)) {
                        places.push(k);
                    }
                }
            }
            let part = |(&tree, places)| self.tree_part(rows, (&members, places), tree);
            let made: Vec<(TreePart, Option<Vec<usize>>)> = if large {
                trees.par_iter().zip(acting).with_max_len(1).map(part).collect()
            } else {
                trees.iter().zip(acting).map(part).collect()
            };
            let mut parts = Vec::with_capacity(made.len());
            for (&tree, (part, span)) in trees.iter().zip(made) {
                spans.extend(span.map(|span| (tree, span)));
                parts.push(part);
            }
            let part_of = |tree: usize| trees.binary_search(&tree).ok().and_then(|k| parts.get(k));
            if large {
                entries = (0..n)
                    .into_par_iter()
                    .with_min_len(ROW_CHUNK)
                    .map(|c| {
                        let on = members.get(c).and_then(|&r| rows.get(r)).map(row_trees);
                        entries_at(c, on.into_iter().flatten().flatten().filter_map(part_of))
                    })
                    .collect();
            }
            for (c, row) in members.iter().enumerate().filter_map(|(c, &r)| rows.get(r).map(|row| (c, row))) {
                for part in row_trees(row).into_iter().flatten().filter_map(part_of).filter(|_| whole) {
                    let Ok(at) = part.places.binary_search(&c) else { continue };
                    for (&r, values) in part.places.iter().zip(part.a.chunks_exact(part.places.len().max(1))) {
                        if let (Some(&v), Some(slot)) = (values.get(at), a.get_mut(r * n + c)) {
                            *slot += v;
                        }
                    }
                }
            }
        } else {
            for tree in trees {
                if self.trees.slot(tree).is_some()
                    && let Some(t) = self.trees.get(tree)
                {
                    spans.push((tree, assemble(t, tree, rows, (&members, 0), &mut a)));
                }
            }
        }
        // Rows on joints' coordinates alone repeat one another in full or not at all (`ALONE`).
        let on_a_body = |row: &Row| row.sides.iter().any(|s| matches!(s, Side::Body { .. }));
        let alone = !members.iter().filter_map(|&r| rows.get(r)).any(on_a_body);
        let pieces: Vec<usize> = members
            .iter()
            .take(if large { n } else { 0 })
            .map(|&r| {
                let mut on = rows.get(r).into_iter().flat_map(row_trees).flatten();
                on.next().filter(|_| on.next().is_none()).unwrap_or(super::groups::SHARED)
            })
            .collect();
        let free: Vec<f64> = members
            .iter()
            .enumerate()
            .map(|(k, &r)| {
                let own = if whole { super::at(&a, n, k, k) } else { super::sparse::entry_of(&entries, k, k) };
                if alone {
                    return ALONE * own;
                }
                kn_math::det::max(rows.get(r).map_or(0.0, |row| self.free_diagonal(row)), own)
            })
            .collect();
        let reduced = kn_body::profile::phase("blk.factor", || Reduced::new(rows, &members, &a, &free));
        Block { rows: members, a, entries, pieces, free, reduced, spans, ..Block::default() }
    }

    /// What a unit impulse along `row` gives the row itself, its diagonal in any block.
    pub(super) fn own_response(&self, row: &Row) -> f64 {
        let mut own = [0.0];
        for tree in row_trees(row).into_iter().flatten().filter(|&t| self.trees.slot(t).is_some()) {
            if let Some(t) = self.trees.get(tree) {
                let _ = assemble(t, tree, core::slice::from_ref(row), (&[0], 0), &mut own);
            }
        }
        let [own] = own;
        own
    }

    /// The rows at `places` of a block as a block of their own, its entries the block's.
    pub(crate) fn share_of(&self, rows: &[Row], block: &Block, places: &[usize]) -> Block {
        let members: Vec<usize> = places.iter().filter_map(|&k| block.rows.get(k)).copied().collect();
        let a: Vec<f64> = places.iter().flat_map(|&i| places.iter().map(move |&k| block.entry(i, k))).collect();
        let free: Vec<f64> = places.iter().filter_map(|&k| block.free.get(k)).copied().collect();
        let mut trees: Vec<usize> =
            members.iter().filter_map(|&r| rows.get(r)).flat_map(|r| row_trees(r).into_iter().flatten()).collect();
        trees.sort_unstable();
        trees.dedup();
        let span = |tree| Some((tree, paths(self.trees.get(tree)?, tree, rows, &members)));
        let spans = trees.into_iter().filter(|&t| self.trees.slot(t).is_some()).filter_map(span).collect();
        let reduced = Reduced::new(rows, &members, &a, &free);
        Block { rows: members, a, free, reduced, spans, ..Block::default() }
    }

    /// The contact rows of `rows` from `first` on as a block, and what a unit impulse along each gives each row of `beside`, a
    /// contact at a time. With `between`, what each row of `beside` gives the others too.
    pub(crate) fn contacts_beside(
        &self,
        rows: &[Row],
        first: usize,
        (beside, between): (&[usize], bool),
    ) -> (Block, Vec<f64>, Vec<f64>) {
        let members: Vec<usize> = beside.iter().copied().chain(first..rows.len()).collect();
        let (from, n) = (beside.len(), members.len());
        let walked = if between { 0 } else { from };
        let mut a = vec![0.0; n * n];
        let mut trees: Vec<usize> = members
            .iter()
            .skip(walked)
            .filter_map(|&r| rows.get(r))
            .flat_map(|r| row_trees(r).into_iter().flatten())
            .collect();
        trees.sort_unstable();
        trees.dedup();
        let mut spans = Vec::new();
        for tree in trees.into_iter().filter(|&tree| self.trees.slot(tree).is_some()) {
            if let Some(t) = self.trees.get(tree) {
                spans.push((tree, assemble(t, tree, rows, (&members, walked), &mut a)));
            }
        }
        let entry = |r: usize, c: usize| super::at(&a, n, r, c);
        let across = (from..n).flat_map(|c| (0..from).map(move |r| (r, c))).map(|(r, c)| entry(r, c)).collect();
        let own = (from..n).flat_map(|r| (from..n).map(move |c| (r, c))).map(|(r, c)| entry(r, c)).collect();
        let among = if between { from } else { 0 };
        let between = (0..among).flat_map(|r| (0..among).map(move |c| (r, c))).map(|(r, c)| entry(r, c)).collect();
        (Block { rows: (first..rows.len()).collect(), a: own, spans, ..Block::default() }, across, between)
    }

    /// Every row's velocity in a block, read in one outward pass over the block's paths of the pending impulses, as
    /// [`Tree::pending_at`] reads them a link at a time.
    pub(crate) fn span_velocities(&mut self, rows: &[Row], block: &Block) -> Vec<f64> {
        for (tree, span) in &block.spans {
            let Some(t) = self.trees.get_mut(*tree) else { continue };
            if !t.pending {
                continue;
            }
            let root = t.root_ia_inv.mul_motion(t.pending_root);
            for &l in span {
                let Some(link) = t.links.get(l) else { continue };
                let dy = &link.dyn_;
                let parent = match link.parent {
                    Parent::Free => {
                        if let Some(link) = t.links.get_mut(l) {
                            link.dyn_.dv = -root;
                            link.dyn_.dqd = DVec3::ZERO;
                        }
                        continue;
                    }
                    Parent::World(_) => Sv::ZERO,
                    Parent::Link(k) => t.links.get(k).map_or(Sv::ZERO, |p| p.dyn_.dv.shift_motion(dy.at - p.dyn_.at)),
                };
                let u_slide = link.slide.as_ref().map_or(DVec3::ZERO, |s| s.pending_u);
                let (v, q, _) = link.changed(parent, (dy.pending_u, u_slide));
                if let Some(link) = t.links.get_mut(l) {
                    link.dyn_.dqd = q;
                    link.dyn_.dv = v;
                }
            }
        }
        block
            .rows
            .iter()
            .map(|&r| {
                let Some(row) = rows.get(r) else { return 0.0 };
                let mut v = 0.0;
                for s in &row.sides {
                    v += match *s {
                        Side::Body { tree, link, j, .. } => self.trees.get(tree).and_then(|t| {
                            t.links.get(link).map(|l| (if t.pending { l.v + l.dyn_.dv } else { l.v }).dot(j))
                        }),
                        Side::Dof { tree, link, j } => self.trees.get(tree).and_then(|t| {
                            t.links.get(link).map(|l| (if t.pending { l.qd + l.dyn_.dqd } else { l.qd }).dot(j))
                        }),
                        Side::Still => Some(0.0),
                    }
                    .unwrap_or(0.0);
                }
                v
            })
            .collect()
    }

    /// Every row's terms of a block.
    pub(super) fn span_terms(&mut self, rows: &[Row], block: &Block, h: f64, relaxing: bool) -> Vec<Terms> {
        let velocities = self.span_velocities(rows, block);
        let none = Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 };
        let of = |(&r, v): (&usize, f64)| rows.get(r).map_or(none, |row| self.terms_at(row, h, v, relaxing));
        block.rows.iter().zip(velocities).map(of).collect()
    }
}

/// Row `r` of a large block's matrix by its entries that are not nought: those of `parts`, the trees it acts on, added where
/// they meet.
fn entries_at<'a>(r: usize, parts: impl Iterator<Item = &'a TreePart>) -> super::sparse::Entries {
    let mut out: super::sparse::Entries = Vec::new();
    for part in parts {
        let m = part.places.len();
        let Some(values) = part.places.binary_search(&r).ok().and_then(|at| part.a.get(at * m..(at + 1) * m)) else {
            continue;
        };
        let theirs = part.places.iter().copied().zip(values.iter().copied()).filter(|e| e.1 != 0.0);
        if out.is_empty() {
            out.reserve_exact(m);
            out.extend(theirs);
            continue;
        }
        let ours = core::mem::take(&mut out);
        out.reserve_exact(ours.len() + m);
        let mut ours = ours.into_iter().peekable();
        for (k, v) in theirs {
            while let Some(e) = ours.next_if(|e| e.0 < k) {
                out.push(e);
            }
            let sum = v + ours.next_if(|e| e.0 == k).map_or(0.0, |e| e.1);
            if sum != 0.0 {
                out.push((k, sum));
            }
        }
        out.extend(ours);
    }
    out
}

/// Tree `tree`'s part of a block's `A` (rows `members`, the columns from `from` on) added into `a`, and the block's paths
/// on it: the links on its rows' paths to the root, by index.
fn assemble(t: &Tree, tree: usize, rows: &[Row], (members, from): (&[usize], usize), a: &mut [f64]) -> Vec<usize> {
    let n = members.len();
    let span = paths(t, tree, rows, members);
    let mut map = vec![usize::MAX; t.links.len()];
    for (i, &l) in span.iter().enumerate() {
        if let Some(m) = map.get_mut(l) {
            *m = i;
        }
    }
    let place = |l: usize| map.get(l).copied().unwrap_or(usize::MAX);
    let mut terms = Vec::with_capacity(2 * n);
    let mut ends = Vec::with_capacity(n + 1);
    ends.push(0);
    for row in members.iter().filter_map(|&r| rows.get(r)) {
        for side in &row.sides {
            match *side {
                Side::Body { tree: tt, link, j, .. } if tt == tree => terms.push(Term::Body(place(link), j)),
                Side::Dof { tree: tt, link, j } if tt == tree => terms.push(Term::Joint(place(link), j)),
                _ => {}
            }
        }
        ends.push(terms.len());
    }
    let of = |c: usize| match (ends.get(c), ends.get(c + 1)) {
        (Some(&s), Some(&e)) => terms.get(s..e).unwrap_or(&[]),
        _ => &[],
    };
    if let Some(halves) = Halves::new(t, (&span, place), (n, of)) {
        halves.add(a, n, from);
        return span;
    }
    let mut w = vec![Work::default(); span.len()];
    let mut values = vec![0.0; n];
    for c in from..n {
        let src = of(c);
        if src.is_empty() {
            continue;
        }
        // A slider's stop and its seal friction: the same joint direction, or its negation, as the column before.
        if let ([Term::Joint(i, j)], Some([Term::Joint(k, l)])) = (src, c.checked_sub(1).filter(|&b| b >= from).map(of))
            && i == k
            && (*j == *l || *j == -*l)
        {
            let sign = if j == l { 1.0 } else { -1.0 };
            for (row, v) in a.chunks_exact_mut(n).zip(&mut values) {
                *v *= sign;
                if let Some(slot) = row.get_mut(c) {
                    *slot += *v;
                }
            }
            continue;
        }
        respond(t, &span, &map, src, &mut w);
        for (r, (row, value)) in a.chunks_exact_mut(n).zip(&mut values).enumerate() {
            let mut v = 0.0;
            for s in of(r) {
                v += match *s {
                    Term::Body(i, j) => w.get(i).map_or(0.0, |x| x.dv.dot(j)),
                    Term::Joint(i, j) => w.get(i).map_or(0.0, |x| x.dq.dot(j)),
                };
            }
            *value = v;
            if let Some(slot) = row.get_mut(c) {
                *slot += v;
            }
        }
    }
    span
}

/// The links on the paths to the root of the rows' links on `tree`, by index.
fn paths(t: &Tree, tree: usize, rows: &[Row], members: &[usize]) -> Vec<usize> {
    let mut seen = vec![false; t.links.len()];
    let mut span = Vec::new();
    for row in members.iter().filter_map(|&r| rows.get(r)) {
        for side in &row.sides {
            let (Side::Dof { tree: tt, link, .. } | Side::Body { tree: tt, link, .. }) = *side else { continue };
            if tt != tree {
                continue;
            }
            let mut at = Some(link);
            while let Some(l) = at {
                match seen.get_mut(l) {
                    Some(s) if !*s => *s = true,
                    _ => break,
                }
                span.push(l);
                at = match t.links.get(l).map(|x| x.parent) {
                    Some(Parent::Link(p)) => Some(p),
                    _ => None,
                };
            }
        }
    }
    span.sort_unstable();
    span
}

/// The response over `span` to the unit impulses `src`, into `w` (by place in `span`; `map` each link's place).
fn respond(t: &Tree, span: &[usize], map: &[usize], src: &[Term], w: &mut [Work]) {
    w.fill(Work::default());
    for s in src {
        match *s {
            Term::Body(i, j) => {
                if let Some(x) = w.get_mut(i) {
                    x.sp -= j;
                    x.dirty = true;
                }
            }
            Term::Joint(i, j) => {
                if let Some(x) = w.get_mut(i) {
                    x.su += j;
                    x.dirty = true;
                }
            }
        }
    }
    let place = |l: usize| map.get(l).copied().unwrap_or(usize::MAX);
    // Inward, leaves first, past the links no impulse reached.
    for (i, &l) in span.iter().enumerate().rev() {
        let (Some(link), Some(x)) = (t.links.get(l), w.get(i).copied()) else { continue };
        if !x.dirty {
            continue;
        }
        let dy = &link.dyn_;
        let Parent::Link(p) = link.parent else {
            if link.parent != Parent::Free
                && let Some(x) = w.get_mut(i)
            {
                x.su -= ut(&dy.s, x.sp);
                if link.slide.is_some() {
                    x.su_slide = link.passed_on(x.sp, x.su).1;
                }
            }
            continue;
        };
        let mut su = x.su;
        let mut su_slide = DVec3::ZERO;
        let ([s0, ..], [u0, ..]) = (dy.s, dy.u);
        let up = if link.slide.is_some() {
            su -= ut(&dy.s, x.sp);
            let up;
            (up, su_slide) = link.passed_on(x.sp, su);
            up
        } else if dy.n == 1 {
            su.x -= s0.dot(x.sp);
            x.sp + u0 * (dy.dinv.x_axis.x * su.x)
        } else {
            su -= ut(&dy.s, x.sp);
            x.sp + u_mul(&dy.u, dy.dinv * su)
        };
        if let Some(x) = w.get_mut(i) {
            x.su = su;
            x.su_slide = su_slide;
        }
        let shift = t.links.get(p).map_or(DVec3::ZERO, |q| dy.at - q.dyn_.at);
        if let Some(parent) = w.get_mut(place(p)) {
            parent.sp += up.shift_force(shift);
            parent.dirty = true;
        }
    }
    // Outward over every link of the paths.
    for (i, &l) in span.iter().enumerate() {
        let Some(link) = t.links.get(l) else { continue };
        let dy = &link.dyn_;
        let parent = match link.parent {
            Parent::Free => {
                if let Some(x) = w.get_mut(i) {
                    x.dv = -t.root_ia_inv.mul_motion(x.sp);
                }
                continue;
            }
            Parent::World(_) => Sv::ZERO,
            Parent::Link(p) => {
                let at = t.links.get(p).map_or(dy.at, |q| q.dyn_.at);
                w.get(place(p)).map_or(Sv::ZERO, |q| q.dv.shift_motion(dy.at - at))
            }
        };
        let Some(x) = w.get_mut(i) else { continue };
        let ([s0, ..], [u0, ..]) = (dy.s, dy.u);
        if link.slide.is_some() {
            (x.dv, x.dq, _) = link.changed(parent, (x.su, x.su_slide));
        } else if dy.n == 1 {
            let q = dy.dinv.x_axis.x * (x.su.x - u0.dot(parent));
            x.dq.x = q;
            x.dv = parent + s0 * q;
        } else {
            x.dq = dy.dinv * (x.su - ut(&dy.u, parent));
            x.dv = parent + u_mul(&dy.s, x.dq);
        }
    }
}
