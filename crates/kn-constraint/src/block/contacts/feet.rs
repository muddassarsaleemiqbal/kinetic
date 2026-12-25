//! What six unit impulses of each of a few bodies give each other, the six walked in together (`halves.rs` has the method, a row at
//! a time).

use kn_articulation::Parent;
use kn_body::spatial::skew;
use kn_body::{Si, Sv};
use kn_math::{DMat3, DVec3};

use crate::part::Part;

/// What a body's six unit impulses leave at a joint on their way in to the root, `u`, and that by its `D⁻¹`: the answers to the three
/// turning ones and to the three pushing ones, a column each.
struct Joint {
    link: usize,
    u: [DMat3; 2],
    q: [DMat3; 2],
}

/// A body's way in: its joints from it to the root, and what comes to a free root, and that by its `I⁻¹`.
struct Way {
    joints: Vec<Joint>,
    root: Option<([DMat3; 4], [DMat3; 4])>,
}

/// The bodies' ways in, and the links on them, by tree.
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

/// A motion given by each of the six forces `p` (turning, pushing; by turning and pushing impulse), of the inverse inertia `i`.
fn moved(i: &Si, [ta, tl, pa, pl]: &[DMat3; 4]) -> [DMat3; 4] {
    let al = i.al.transpose();
    [i.aa * *ta + i.al * *pa, i.aa * *tl + i.al * *pl, al * *ta + i.ll * *pa, al * *tl + i.ll * *pl]
}

impl Feet {
    /// The ways in of the bodies `on` (tree, link); none where a joint slides in a bushing, whose two parts are solved one after the
    /// other.
    pub(super) fn new(part: &Part<'_>, on: &[(usize, usize)]) -> Option<Self> {
        let mut spans: Vec<(usize, Vec<usize>)> = Vec::new();
        let mut ways = Vec::with_capacity(on.len());
        for &(tree, link) in on {
            let t = part.trees.get(tree)?;
            // What six unit impulses at the body are where the walk stands, turning over pushing: `−1` at the body itself.
            let still = -DMat3::IDENTITY;
            let mut p = [still, DMat3::ZERO, DMat3::ZERO, still];
            let mut way = Way { joints: Vec::with_capacity(4), root: None };
            if !spans.iter().any(|s| s.0 == tree) {
                spans.push((tree, Vec::with_capacity(8)));
            }
            let span = spans.iter_mut().find(|s| s.0 == tree).map(|s| &mut s.1)?;
            let mut at = Some(link);
            while let Some(l) = at {
                let link = t.links.get(l).filter(|link| link.slide.is_none())?;
                if !span.contains(&l) {
                    span.push(l);
                }
                let dy = &link.dyn_;
                let [ta, tl, pa, pl] = p;
                if link.parent == Parent::Free {
                    way.root = Some((p, moved(&t.root_ia_inv, &p)));
                    break;
                }
                if dy.n > 0 {
                    // `u = −Sᵀ p`, `q = D⁻¹ u`, and on to the parent goes `p + U q`.
                    let u = [onto(&dy.s, dy.n, ta, pa), onto(&dy.s, dy.n, tl, pl)];
                    let q = [dy.dinv * u[0], dy.dinv * u[1]];
                    let [x, y, z] = dy.u;
                    let turns = DMat3::from_cols(x.ang, y.ang, z.ang);
                    let pushes = DMat3::from_cols(x.lin, y.lin, z.lin);
                    p = [ta + turns * q[0], tl + turns * q[1], pa + pushes * q[0], pl + pushes * q[1]];
                    way.joints.push(Joint { link: l, u, q });
                }
                let Parent::Link(up) = link.parent else { break };
                let by = skew(dy.at - t.links.get(up)?.dyn_.at);
                p = [p[0] + by * p[2], p[1] + by * p[3], p[2], p[3]];
                at = Some(up);
            }
            ways.push(way);
        }
        for (_, span) in &mut spans {
            span.sort_unstable();
        }
        spans.sort_unstable_by_key(|s| s.0);
        Some(Self { ways, spans })
    }

    /// What a unit impulse of each of the bodies `on` gives each, six rows a body, a body's six columns together.
    pub(super) fn among(&self, on: &[(usize, usize)]) -> Vec<[f64; 6]> {
        let n = on.len();
        let mut out = vec![[0.0; 6]; 6 * n * n];
        let mut put = |(a, b): (usize, usize), m: &[[DMat3; 2]; 2]| {
            for (r, rows) in m.iter().enumerate() {
                let [left, right] = rows.map(|m| m.transpose().to_cols_array_2d());
                for (k, ([x, y, z], [u, v, w])) in left.into_iter().zip(right).enumerate() {
                    if let Some(slot) = out.get_mut((6 * a + 3 * r + k) * n + b) {
                        *slot = [x, y, z, u, v, w];
                    }
                }
            }
        };
        for (a, (way, body)) in self.ways.iter().zip(on).enumerate() {
            for (b, (other, theirs)) in self.ways.iter().zip(on).enumerate().take(a + 1) {
                if body.0 != theirs.0 {
                    continue;
                }
                let mut m = [[DMat3::ZERO; 2]; 2];
                if let (Some((p, _)), Some((_, by))) = (&way.root, &other.root) {
                    let [ta, tl, pa, pl] = p;
                    let (ta, tl, pa, pl) = (ta.transpose(), tl.transpose(), pa.transpose(), pl.transpose());
                    let [va, vl, wa, wl] = *by;
                    m = [[ta * va + pa * wa, ta * vl + pa * wl], [tl * va + pl * wa, tl * vl + pl * wl]];
                }
                for joint in &way.joints {
                    let Some(shared) = other.joints.iter().find(|j| j.link == joint.link) else { continue };
                    let ([u, v], [q, r]) = ([joint.u[0].transpose(), joint.u[1].transpose()], shared.q);
                    let add = [[u * q, u * r], [v * q, v * r]];
                    for (m, add) in m.iter_mut().flatten().zip(add.into_iter().flatten()) {
                        *m += add;
                    }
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
