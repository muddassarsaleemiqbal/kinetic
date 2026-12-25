//! What six unit impulses of each of a few bodies give each other, the six walked in together (`halves.rs` has the method, a row at
//! a time), and with them those of the rows that are solved beside the contacts, six rows at a time.

use kn_articulation::Parent;
use kn_body::spatial::skew;
use kn_body::{Si, Sv};
use kn_math::{DMat3, DVec3};

use crate::part::Part;
use crate::rows::{Row, Side};
use crate::solve::near::onto::{EMPTY, Square};

/// What six impulses leave at a joint on their way in to the root, `u`, and that by its `D⁻¹`: the first three's answers and the
/// last three's, a column each.
#[derive(Clone, Copy)]
struct Joint {
    tree: usize,
    link: usize,
    u: [DMat3; 2],
    q: [DMat3; 2],
}

/// The joints there are between a limb's end and the root, as a rule.
const LONG: usize = 4;

/// Six impulses on their way in, a column each: their turning parts, the first three's and the last three's, and their pushing ones.
type Impulses = [DMat3; 4];

/// Six impulses' way in: its joints from where they push to the root, and what comes to each free root, and that by its `I⁻¹`.
#[derive(Default)]
struct Way {
    joints: Vec<Joint>,
    roots: Vec<(usize, Impulses, Impulses)>,
}

/// The impulses' ways in, six by six, and the links on them, by tree.
pub(super) struct Feet {
    ways: Vec<Way>,
    pub(super) spans: Vec<(usize, Vec<usize>)>,
}

/// `−Sᵀ p` for the first `n` columns of `s`, `p` three impulses, a column each: their turning parts and their pushing ones.
fn onto(s: &[Sv; 3], n: usize, turning: DMat3, pushing: DMat3) -> DMat3 {
    let (a, l) = (turning.transpose(), pushing.transpose());
    let row = |k: usize, s: &Sv| if k < n { -(a * s.ang + l * s.lin) } else { DVec3::ZERO };
    let [x, y, z] = s;
    DMat3::from_cols(row(0, x), row(1, y), row(2, z)).transpose()
}

/// A motion given by each of the six forces `p`, of the inverse inertia `i`.
fn moved(i: &Si, [ta, tl, pa, pl]: &Impulses) -> Impulses {
    let al = i.al.transpose();
    [i.aa * *ta + i.al * *pa, i.aa * *tl + i.al * *pl, al * *ta + i.ll * *pa, al * *tl + i.ll * *pl]
}

/// Adds `by` to `to`.
fn sum<const N: usize>(to: &mut [DMat3; N], by: &[DMat3; N]) {
    to.iter_mut().zip(by).for_each(|(to, by)| *to += *by);
}

/// Three columns, the one at `k` being `v`.
fn column(k: usize, v: DVec3) -> DMat3 {
    let at = |c: usize| if c == k { v } else { DVec3::ZERO };
    DMat3::from_cols(at(0), at(1), at(2))
}

impl Way {
    /// Adds the way in from `link` of `tree` of six impulses at it, `p` being less them, and `turns` more on its joint's own
    /// coordinates; none where a joint slides in a bushing, whose two parts are solved one after the other.
    fn walk(
        &mut self,
        part: &Part<'_>,
        (tree, link): (usize, usize),
        (mut p, turns): (Impulses, Option<[DMat3; 2]>),
        span: &mut Vec<usize>,
    ) -> Option<()> {
        let t = part.trees.get(tree)?;
        let mut turns = turns;
        let mut at = Some(link);
        while let Some(l) = at {
            let link = t.links.get(l).filter(|link| link.slide.is_none())?;
            if !span.contains(&l) {
                span.push(l);
            }
            let dy = &link.dyn_;
            let [ta, tl, pa, pl] = p;
            if link.parent == Parent::Free {
                let by = moved(&t.root_ia_inv, &p);
                if let Some((_, was, gave)) = self.roots.iter_mut().find(|r| r.0 == tree) {
                    sum(was, &p);
                    sum(gave, &by);
                } else {
                    self.roots.push((tree, p, by));
                }
                break;
            }
            if dy.n > 0 {
                // `u = −Sᵀ p`, `q = D⁻¹ u`, and on to the parent goes `p + U q`.
                let mut u = [onto(&dy.s, dy.n, ta, pa), onto(&dy.s, dy.n, tl, pl)];
                if let Some(turns) = turns.take() {
                    sum(&mut u, &turns);
                }
                let q = [dy.dinv * u[0], dy.dinv * u[1]];
                let [x, y, z] = dy.u;
                let turns = DMat3::from_cols(x.ang, y.ang, z.ang);
                let pushes = DMat3::from_cols(x.lin, y.lin, z.lin);
                p = [ta + turns * q[0], tl + turns * q[1], pa + pushes * q[0], pl + pushes * q[1]];
                if let Some(joint) = self.joints.iter_mut().find(|j| (j.link, j.tree) == (l, tree)) {
                    sum(&mut joint.u, &u);
                    sum(&mut joint.q, &q);
                } else {
                    self.joints.push(Joint { tree, link: l, u, q });
                }
            }
            let Parent::Link(up) = link.parent else { break };
            let by = skew(dy.at - t.links.get(up)?.dyn_.at);
            p = [p[0] + by * p[2], p[1] + by * p[3], p[2], p[3]];
            at = Some(up);
        }
        Some(())
    }

    /// The way in of a unit impulse along each of the `rows`, six at most.
    fn along<'r>(
        part: &Part<'_>,
        rows: impl Iterator<Item = &'r Row> + Clone,
        spans: &mut Vec<(usize, Vec<usize>)>,
    ) -> Option<Self> {
        let sides = || rows.clone().enumerate().flat_map(|(k, row)| row.sides.iter().map(move |side| (k, side)));
        let mut from: Vec<(usize, usize)> = Vec::with_capacity(4);
        for (_, side) in sides() {
            if let Side::Body { tree, link, .. } | Side::Dof { tree, link, .. } = *side
                && !from.contains(&(tree, link))
            {
                from.push((tree, link));
            }
        }
        let mut way = Self::default();
        way.joints.reserve(LONG);
        for at in from {
            let (mut p, mut turns) = ([DMat3::ZERO; 4], None);
            for (k, side) in sides() {
                let (half, k) = (k / 3, k % 3);
                match *side {
                    Side::Body { tree, link, j, .. } if (tree, link) == at => {
                        let [ta, tl, pa, pl] = &mut p;
                        let (turning, pushing) = if half == 0 { (ta, pa) } else { (tl, pl) };
                        *turning -= column(k, j.ang);
                        *pushing -= column(k, j.lin);
                    }
                    Side::Dof { tree, link, j } if (tree, link) == at => {
                        let turns: &mut [DMat3; 2] = turns.get_or_insert([DMat3::ZERO; 2]);
                        if let Some(turns) = turns.get_mut(half) {
                            *turns += column(k, j);
                        }
                    }
                    _ => {}
                }
            }
            way.walk(part, at, (p, turns), span_of(spans, at.0)?)?;
        }
        Some(way)
    }
}

/// The links of `tree` among `spans`.
fn span_of(spans: &mut Vec<(usize, Vec<usize>)>, tree: usize) -> Option<&mut Vec<usize>> {
    if !spans.iter().any(|s| s.0 == tree) {
        spans.push((tree, Vec::with_capacity(2 * LONG)));
    }
    spans.iter_mut().find(|s| s.0 == tree).map(|s| &mut s.1)
}

impl Feet {
    /// The ways in of the bodies `on` (tree, link); none where a joint slides in a bushing.
    pub(super) fn new(part: &Part<'_>, on: &[(usize, usize)]) -> Option<Self> {
        let mut out = Self { ways: Vec::with_capacity(on.len()), spans: Vec::with_capacity(2) };
        out.bodies(part, on)?;
        Some(out.in_order())
    }

    /// The ways in of the bodies `on`, and after them those of the rows `held`, by sixes.
    pub(super) fn beside(part: &Part<'_>, held: &[&Row], on: &[(usize, usize)]) -> Option<Self> {
        let mut out =
            Self { ways: Vec::with_capacity(held.len().div_ceil(6) + on.len()), spans: Vec::with_capacity(2) };
        out.bodies(part, on)?;
        for six in held.chunks(6) {
            let way = Way::along(part, six.iter().copied(), &mut out.spans)?;
            out.ways.push(way);
        }
        Some(out.in_order())
    }

    /// Adds the ways in of the bodies `on`.
    fn bodies(&mut self, part: &Part<'_>, on: &[(usize, usize)]) -> Option<()> {
        for &body in on {
            // What six unit impulses at the body are where the walk stands: `−1` at the body itself.
            let still = -DMat3::IDENTITY;
            let mut way = Way { joints: Vec::with_capacity(LONG), roots: Vec::with_capacity(1) };
            way.walk(part, body, ([still, DMat3::ZERO, DMat3::ZERO, still], None), span_of(&mut self.spans, body.0)?)?;
            self.ways.push(way);
        }
        Some(())
    }

    fn in_order(mut self) -> Self {
        for (_, span) in &mut self.spans {
            span.sort_unstable();
        }
        self.spans.sort_unstable_by_key(|s| s.0);
        self
    }

    /// What a unit impulse of each of the sixes gives each, a six's row of blocks at a time.
    pub(super) fn among(&self) -> Vec<Square> {
        let n = self.ways.len();
        let mut out = vec![EMPTY; n * n];
        let mut put = |(a, b): (usize, usize), m: &[[DMat3; 2]; 2]| {
            let Some(block) = out.get_mut(a * n + b) else { return };
            let rows = m.iter().flat_map(|rows| {
                let [left, right] = rows.map(|m| m.transpose().to_cols_array_2d());
                left.into_iter().zip(right)
            });
            for (slot, ([x, y, z], [u, v, w])) in block.iter_mut().zip(rows) {
                *slot = [x, y, z, u, v, w];
            }
        };
        for (a, way) in self.ways.iter().enumerate() {
            for (b, other) in self.ways.iter().enumerate().take(a + 1) {
                let mut m = [[DMat3::ZERO; 2]; 2];
                let mut meets = false;
                for (tree, p, _) in &way.roots {
                    let Some((.., by)) = other.roots.iter().find(|r| r.0 == *tree) else { continue };
                    let [ta, tl, pa, pl] = p;
                    let (ta, tl, pa, pl) = (ta.transpose(), tl.transpose(), pa.transpose(), pl.transpose());
                    let [va, vl, wa, wl] = *by;
                    let add = [[ta * va + pa * wa, ta * vl + pa * wl], [tl * va + pl * wa, tl * vl + pl * wl]];
                    m.iter_mut().zip(&add).for_each(|(m, add)| sum(m, add));
                    meets = true;
                }
                for joint in &way.joints {
                    let same = |j: &&Joint| (j.link, j.tree) == (joint.link, joint.tree);
                    let Some(shared) = other.joints.iter().find(same) else { continue };
                    let ([u, v], [q, r]) = ([joint.u[0].transpose(), joint.u[1].transpose()], shared.q);
                    let add = [[u * q, u * r], [v * q, v * r]];
                    m.iter_mut().zip(&add).for_each(|(m, add)| sum(m, add));
                    meets = true;
                }
                if !meets {
                    continue;
                }
                put((a, b), &m);
                if a != b {
                    let [[x, y], [z, w]] = m.map(|m| m.map(|m| m.transpose()));
                    put((b, a), &[[x, z], [y, w]]);
                }
            }
        }
        out
    }
}
