//! The branches of a radial part summed by local node, and the elements' evaluations that feed them.
//!
//! The linear elements are evaluated once a solve from compact records of their own (`plan::Lin`), in their order, and
//! summed as they are; the nonlinear ones each iteration through [`Part::add_edges`] into sums of their own, kept
//! only for the nodes their branches reach (`Plan::slot`; every other node's are zero, as read). Either way each
//! node's sums are the same additions in the same order as the elements', so the two paths agree bit for bit.

use super::plan::{Kind, LinEdge, MOST_TERMINALS, Plan, Shape};
use crate::Scalar;
use crate::element::{Ctx, Element, Line};

/// One node's branches of one kind: those to its parent (the flow from the parent into them, `g (x_p − x) + c`), its
/// shunts (the flow out, `g x + b`), its share of the Jacobian's diagonal, and the flows out of it where they were
/// evaluated.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(super) struct Sums<S: Scalar> {
    pub(super) up_g: S,
    pub(super) up_c: S,
    pub(super) shunt_g: S,
    pub(super) shunt_b: S,
    pub(super) diag: S,
    pub(super) sums: S,
}

impl<S: Scalar> Sums<S> {
    const ZERO: Self =
        Self { up_g: S::ZERO, up_c: S::ZERO, shunt_g: S::ZERO, shunt_b: S::ZERO, diag: S::ZERO, sums: S::ZERO };
}

/// The branches of one kind (the linear or the nonlinear elements'), by local node.
#[derive(Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Part<S: Scalar> {
    pub(super) at: Vec<Sums<S>>,
}

impl<S: Scalar> Part<S> {
    /// Every node's sums zero, `len` of them.
    pub(super) fn reset(&mut self, len: usize) {
        if self.at.len() == len {
            self.at.fill(Sums::ZERO);
        } else {
            self.at.clear();
            self.at.resize(len, Sums::ZERO);
        }
    }

    /// The sums at `slot`, zero where there are none.
    pub(super) fn of(&self, slot: u32) -> Sums<S> {
        self.at.get(index(slot)).copied().unwrap_or(Sums::ZERO)
    }

    /// The linear elements evaluated at the potentials `x` and summed in their order, each read from its compact
    /// record (`plan::Lin`): a harness's solve finds each rig's data out of cache, and the records are read in a
    /// stream. `None` if an element breaks its declared branches or a node is missing, the sums then unfinished.
    pub(super) fn linear(&mut self, plan: &Plan, all: &[Box<dyn Element<S>>], ctx: &Ctx, x: &[S]) -> Option<()> {
        if plan.records.lin_bound > self.at.len() {
            return None;
        }
        let mut e = Evaluated::default();
        let mut edges = plan.records.lin_edges.iter();
        // Zero while every branch told so far is finite: anything else times zero is not a number, and stays in the sum.
        let mut sound = S::ZERO;
        for lin in &plan.records.lins {
            let n = usize::from(lin.n);
            // A terminal the element has not got reads the reference.
            let [a, b, c, d] = lin.nodes.map(index);
            e.v = [*x.get(a)?, *x.get(b)?, *x.get(c)?, *x.get(d)?];
            let element = all.get(index(lin.element))?;
            let mut lines = [Line::default(); 2];
            if lin.in_order && element.lines(ctx, e.v.get(..n)?, &mut lines) {
                self.add_lines(&mut edges, lin.edges, &e.v, (&lines, &lines), &mut sound)?;
                continue;
            }
            // Whole fixed arrays, zeroed by a few stores where a slice's fill calls `memset`; only the first `n`
            // and `n * n` are read.
            e.f = [S::ZERO; MOST_TERMINALS];
            e.j = [S::ZERO; MOST_TERMINALS * MOST_TERMINALS];
            element.eval(ctx, e.v.get(..n)?, e.f.get_mut(..n)?, e.j.get_mut(..n * n)?);
            e.n = n;
            let ok = match lin.kind {
                Kind::General => holds(plan.shapes.get(index(lin.k))?, &e),
                kind => holds_kind(kind, &e),
            };
            if !ok {
                return None;
            }
            self.add_edges(&mut edges, lin.edges, &e, &e.f)?;
        }
        sound.finite().then_some(())
    }

    /// Adds the next `count` of `edges`, one element's branches as [`Element::lines`] gave them at its terminal
    /// potentials `v`: each sum the one [`Part::add_edges`] makes from the same numbers read out of a Jacobian.
    /// `here` holds their flows where the iteration stands. `None` if a slope is below zero; `sound` stops being zero
    /// if a number is not finite.
    #[inline(always)]
    pub(super) fn add_lines<'a>(
        &mut self,
        edges: &mut impl Iterator<Item = &'a LinEdge>,
        count: u8,
        v: &[S; MOST_TERMINALS],
        (lines, here): (&[Line<S>; 2], &[Line<S>; 2]),
        sound: &mut S,
    ) -> Option<()> {
        // Terminal `t`'s branch's slope, and the flow into the element there, out at a pair's second: as linearised, and
        // where the iteration stands.
        let mut side = |t: u8| {
            let into = |l: &Line<S>| if t.is_multiple_of(2) { l.flow } else { S::ZERO - l.flow };
            let k = usize::from(t / 2);
            let (l, x) = (lines.get(k)?, here.get(k)?);
            *sound += (l.slope + l.flow + x.flow) * S::ZERO;
            (l.slope.parts()[0] >= 0.0).then_some((l.slope, into(l), into(x)))
        };
        for _ in 0..count {
            match *edges.next()? {
                LinEdge::Up { child, parent, parent_side, child_side } => {
                    let ((g, f, xp), (_, _, xc)) = (side(parent_side)?, side(child_side)?);
                    let c = f - g * (*v.get(usize::from(parent_side))? - *v.get(usize::from(child_side))?);
                    let s = self.at.get_mut(index(child))?;
                    s.up_g += g;
                    s.up_c += c;
                    s.diag += g;
                    s.sums += xc;
                    let q = self.at.get_mut(index(parent))?;
                    q.diag += g;
                    q.sums += xp;
                }
                LinEdge::Shunt { node, t } => {
                    let (g, f, x) = side(t)?;
                    let s = self.at.get_mut(index(node))?;
                    s.shunt_g += g;
                    s.shunt_b += f - g * *v.get(usize::from(t))?;
                    s.diag += g;
                    s.sums += x;
                }
            }
        }
        Some(())
    }

    /// Adds the next `count` of `edges`, one element's branches linearised at its terminal potentials `e.v` (flows
    /// `e.f`, Jacobian `e.j`), with its flows at the iteration's potentials `fx`.
    pub(super) fn add_edges<'a>(
        &mut self,
        edges: &mut impl Iterator<Item = &'a LinEdge>,
        count: u8,
        e: &Evaluated<S>,
        fx: &[S; MOST_TERMINALS],
    ) -> Option<()> {
        let n = e.n;
        for _ in 0..count {
            match *edges.next()? {
                LinEdge::Up { child, parent, parent_side, child_side } => {
                    let (ps, cs) = (usize::from(parent_side), usize::from(child_side));
                    if ps >= n || cs >= n {
                        return None;
                    }
                    let g = *e.j.get(ps * n + ps)?;
                    let c = *e.f.get(ps)? - g * (*e.v.get(ps)? - *e.v.get(cs)?);
                    let (xp, xc) = (*fx.get(ps)?, *fx.get(cs)?);
                    let s = self.at.get_mut(index(child))?;
                    s.up_g += g;
                    s.up_c += c;
                    s.diag += g;
                    s.sums += xc;
                    let q = self.at.get_mut(index(parent))?;
                    q.diag += g;
                    q.sums += xp;
                }
                LinEdge::Shunt { node, t } => {
                    let t = usize::from(t);
                    if t >= n {
                        return None;
                    }
                    let g = *e.j.get(t * n + t)?;
                    let b = *e.f.get(t)? - g * *e.v.get(t)?;
                    let x = *fx.get(t)?;
                    let s = self.at.get_mut(index(node))?;
                    s.shunt_g += g;
                    s.shunt_b += b;
                    s.diag += g;
                    s.sums += x;
                }
            }
        }
        Some(())
    }
}

/// A plan's compact index as an index.
pub(super) fn index(u: u32) -> usize {
    usize::try_from(u).unwrap_or(usize::MAX)
}

/// An element evaluated on the stack: where it was linearised, its flows and Jacobian there, and its flows where the
/// iteration stands (the same unless a junction limited its step).
pub(super) struct Evaluated<S: Scalar> {
    pub(super) n: usize,
    pub(super) v: [S; MOST_TERMINALS],
    pub(super) f: [S; MOST_TERMINALS],
    pub(super) j: [S; MOST_TERMINALS * MOST_TERMINALS],
    pub(super) fx: [S; MOST_TERMINALS],
}

impl<S: Scalar> Default for Evaluated<S> {
    fn default() -> Self {
        Self {
            n: 0,
            v: [S::ZERO; MOST_TERMINALS],
            f: [S::ZERO; MOST_TERMINALS],
            j: [S::ZERO; MOST_TERMINALS * MOST_TERMINALS],
            fx: [S::ZERO; MOST_TERMINALS],
        }
    }
}

impl<S: Scalar> Evaluated<S> {
    pub(super) fn at(e: &dyn Element<S>, ctx: &Ctx, v: [S; MOST_TERMINALS], n: usize) -> Option<Self> {
        let (mut f, mut j) = ([S::ZERO; MOST_TERMINALS], [S::ZERO; MOST_TERMINALS * MOST_TERMINALS]);
        e.eval(ctx, v.get(..n)?, f.get_mut(..n)?, j.get_mut(..n * n)?);
        Some(Self { n, v, f, j, fx: f })
    }
}

/// Whether an element's evaluation keeps its declared branches (`Branch`): no Jacobian entry between two of them,
/// each pair `g [[1, −1], [−1, 1]]` with its flows opposite, each conductance real, finite and not negative, every
/// flow finite.
pub(super) fn holds<S: Scalar>(shape: &Shape, e: &Evaluated<S>) -> bool {
    if shape.kind != Kind::General {
        return holds_kind(shape.kind, e);
    }
    let n = shape.n;
    let at = |r: usize, c: usize| e.j.get(r * n + c).copied().unwrap_or(S::ZERO);
    let flow = |r: usize| e.f.get(r).copied().unwrap_or(S::ZERO);
    let mut between = shape.between;
    while between != 0 {
        let k = usize::try_from(between.trailing_zeros()).unwrap_or(usize::MAX);
        if e.j.get(k).is_some_and(|&x| x != S::ZERO) {
            return false;
        }
        between &= between - 1;
    }
    e.f.iter().take(n).all(|f| f.finite())
        && shape.pairs.iter().take(shape.pair_count).all(|&(a, b)| {
            let g = at(a, a);
            conductance(g) && at(a, b) == -g && at(b, a) == -g && at(b, b) == g && flow(b) == -flow(a)
        })
        && shape.shunts.iter().take(shape.shunt_count).all(|&a| conductance(at(a, a)))
}

/// A conductance as a declared branch's must be: real, finite and not negative.
fn conductance<S: Scalar>(g: S) -> bool {
    let [re, im] = g.parts();
    re >= 0.0 && re.is_finite() && im == 0.0
}

/// [`holds`] for the common shapes, read directly without the masks: one shunt, one pair, and a cable's pair on
/// terminals 0 and 1 with a shunt on terminal 2 that does not couple to it. `false` for [`Kind::General`].
pub(super) fn holds_kind<S: Scalar>(kind: Kind, e: &Evaluated<S>) -> bool {
    let n = e.n;
    let at = |r: usize, c: usize| e.j.get(r * n + c).copied().unwrap_or(S::ZERO);
    let flow = |r: usize| e.f.get(r).copied().unwrap_or(S::ZERO);
    match kind {
        Kind::Shunt => conductance(at(0, 0)) && flow(0).finite(),
        Kind::Pair => {
            let (g, f0) = (at(0, 0), flow(0));
            conductance(g) && f0.finite() && at(0, 1) == -g && at(1, 0) == -g && at(1, 1) == g && flow(1) == -f0
        }
        Kind::Cable => {
            let (g, f0, g2, f2) = (at(0, 0), flow(0), at(2, 2), flow(2));
            conductance(g)
                && conductance(g2)
                && f0.finite()
                && f2.finite()
                && at(0, 1) == -g
                && at(1, 0) == -g
                && at(1, 1) == g
                && flow(1) == -f0
                && at(0, 2) == S::ZERO
                && at(1, 2) == S::ZERO
                && at(2, 0) == S::ZERO
                && at(2, 1) == S::ZERO
        }
        Kind::General => false,
    }
}
