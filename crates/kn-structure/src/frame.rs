//! A rigid group's welds as a space frame: the load each weld carries, found by the direct stiffness method.
//!
//! Parts welded into one rigid body still carry their loads through the welds, and where the welds close loops (a
//! plate of parts welded to all four neighbours) the share each weld takes is statically indeterminate: it follows
//! the welds' stiffnesses. A spanning tree of the welds put a whole wagon's weight on its root weld. So each part is
//! a node with six degrees of freedom, each weld a straight Euler-Bernoulli beam between two nodes, and the frame's
//! stiffness `K u = f` is solved for the nodes' small displacements; each weld's end forces follow from its own
//! stiffness (McGuire, Gallagher & Ziemian, *Matrix Structural Analysis*, 2nd ed., 2000, chapters 4 and 5; the
//! 12 × 12 beam stiffness is their eq. 4.34).
//!
//! **Loads (inertia relief).** The group is a free body: its loads are the supports' reactions where they act
//! (joints, contacts), gravity, and the inertia of its rigid motion. The rigid acceleration is found from the
//! applied loads themselves, `m a = Σ F + m g` and `I α + ω × I ω = Σ M` about the centre of mass, and each part
//! carries `m_i (g − a_i)` and its own inertial moment, so the loads balance exactly and no support is assumed (the
//! "inertia relief" of MSC Nastran, *Linear Static Analysis User's Guide*, section 7.3). One node is then held
//! still to remove the six rigid motions; with balanced loads its reaction is zero.
//!
//! The stiffness depends only on the parts' places and the welds' sections, in the group's own frame, so it is
//! factorised once per group (`kn-sparse`) and each solve costs only the triangular substitutions; groups of the
//! same parts and welds may share one [`Frame`].

use kn_math::{DMat3, DQuat, DVec3};
use kn_sparse::{Lu, SolveError, minimum_degree};
use kn_units::{KilogramMetersSquared, Kilograms};

use crate::Member;

/// A part of a frame: where its centre is in the group's frame (m), its mass and its own principal inertia along
/// the group's axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Node {
    /// Its centre, group frame (m).
    pub at: DVec3,
    /// Its mass.
    pub mass: Kilograms,
    /// Its principal moments of inertia about its centre, along the group's x, y and z.
    pub inertia: [KilogramMetersSquared; 3],
}

/// A weld between nodes `a` and `b`: a straight beam between their centres, of `member`'s section and material.
/// Its frame's x runs from `a` to `b`; its section's y and z are that frame's (`DQuat::from_rotation_arc` from the
/// group's x).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Beam {
    /// The node at its start.
    pub a: usize,
    /// The node at its end.
    pub b: usize,
    /// Its section and material.
    pub member: Member,
}

/// A load applied at a node, in the group's frame: a support's reaction, a contact's push, a pull (N, N·m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Load {
    /// The node it acts at.
    pub node: usize,
    /// Its force (N).
    pub force: DVec3,
    /// Its moment (N·m).
    pub moment: DVec3,
}

/// A beam's stiffness in its own frame as 3 × 3 blocks (forces and moments at ends a and b), and its frame.
#[derive(Clone, Copy, Debug)]
struct Element {
    a: usize,
    b: usize,
    /// Its section and material.
    member: Member,
    /// The beam's frame in the group's.
    rotation: DMat3,
    half: f64,
    /// The blocks `aa`, `ab`, `ba` and `bb`, each `[[ff, fm], [mf, mm]]` (rows the first end's force or moment,
    /// columns the second end's displacement or rotation); `ba` is `abᵀ`.
    aa: Blocks,
    ab: Blocks,
    ba: Blocks,
    bb: Blocks,
}

/// The six rigid motions' loads, from [`Frame::member_loads`]: the rigid acceleration the loads give, for checks.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Relief {
    /// The centre of mass's acceleration (m/s²), group frame.
    pub accel: DVec3,
    /// The angular acceleration (rad/s²), group frame.
    pub alpha: DVec3,
}

/// A frame of parts and welds, its stiffness factorised.
#[derive(Clone, Debug)]
pub struct Frame {
    nodes: Vec<Node>,
    elements: Vec<Element>,
    mass: f64,
    centre: DVec3,
    inertia: DMat3,
    lu: Option<Lu<f64>>,
}

/// A 6 × 6 stiffness as 3 × 3 blocks, `[[ff, fm], [mf, mm]]`.
type Blocks = [[DMat3; 2]; 2];

/// A 3 × 3 matrix from its rows.
fn rows(r: [[f64; 3]; 3]) -> DMat3 {
    let [a, b, c] = r;
    DMat3::from_cols_array_2d(&[a, b, c]).transpose()
}

/// The diagonal matrix of `d`.
fn diag(x: f64, y: f64, z: f64) -> DMat3 {
    DMat3::from_diagonal(DVec3::new(x, y, z))
}

impl Element {
    /// The beam between `a` at `pa` and `b` at `pb` (McGuire et al., eq. 4.34).
    fn new(beam: &Beam, pa: DVec3, pb: DVec3) -> Option<Self> {
        let span = pb - pa;
        let l = span.length();
        if l <= 0.0 || !l.is_finite() {
            return None;
        }
        let m = beam.member;
        let e = m.material.youngs_modulus.value();
        let g = e / (2.0 * (1.0 + m.material.poissons_ratio));
        let area = m.section.area().value();
        let [iy, iz] = m.section.second_moments().map(kn_units::MetersToFourth::value);
        let j = m.section.torsion_constant().value();
        let (ax, tor) = (e * area / l, g * j / l);
        let (c1, c2, c3, c4) =
            (12.0 * e * iz / (l * l * l), 6.0 * e * iz / (l * l), 4.0 * e * iz / l, 2.0 * e * iz / l);
        let (d1, d2, d3, d4) =
            (12.0 * e * iy / (l * l * l), 6.0 * e * iy / (l * l), 4.0 * e * iy / l, 2.0 * e * iy / l);
        // Bending about z couples v (y) with θz; about y, w (z) with θy, the opposite sign.
        let aa = [
            [diag(ax, c1, d1), rows([[0.0; 3], [0.0, 0.0, c2], [0.0, -d2, 0.0]])],
            [rows([[0.0; 3], [0.0, 0.0, -d2], [0.0, c2, 0.0]]), diag(tor, d3, c3)],
        ];
        let ab = [
            [diag(-ax, -c1, -d1), rows([[0.0; 3], [0.0, 0.0, c2], [0.0, -d2, 0.0]])],
            [rows([[0.0; 3], [0.0, 0.0, d2], [0.0, -c2, 0.0]]), diag(-tor, d4, c4)],
        ];
        let bb = [
            [diag(ax, c1, d1), rows([[0.0; 3], [0.0, 0.0, -c2], [0.0, d2, 0.0]])],
            [rows([[0.0; 3], [0.0, 0.0, d2], [0.0, -c2, 0.0]]), diag(tor, d3, c3)],
        ];
        let rotation = DMat3::from_quat(DQuat::from_rotation_arc(DVec3::X, span / l));
        // `ba` is `abᵀ`: its (i, j) block is the transpose of ab's (j, i).
        let [[ff, fm], [mf, mm]] = ab;
        let ba = [[ff.transpose(), mf.transpose()], [fm.transpose(), mm.transpose()]];
        Some(Self { a: beam.a, b: beam.b, member: m, rotation, half: l / 2.0, aa, ab, ba, bb })
    }

    /// Block `(p, q)` of the beam's stiffness in the group's frame, `p, q` 0 for end a and 1 for end b, as
    /// `[[ff, fm], [mf, mm]]`.
    fn global(&self, p: usize, q: usize) -> Blocks {
        let r = self.rotation;
        let [[ff, fm], [mf, mm]] = match (p, q) {
            (0, 0) => self.aa,
            (0, _) => self.ab,
            (1, 1) => self.bb,
            _ => self.ba,
        };
        let turn = |m: DMat3| r * m * r.transpose();
        [[turn(ff), turn(fm)], [turn(mf), turn(mm)]]
    }
}

/// Node `n`'s first unknown, or `None` for node 0, which is held still.
fn first(n: usize) -> Option<usize> {
    n.checked_sub(1).map(|k| 6 * k)
}

impl Frame {
    /// The frame of `nodes` joined by `beams`, its stiffness factorised.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] when the welds do not join every node to node 0, or a beam has no length.
    pub fn new(nodes: Vec<Node>, beams: &[Beam]) -> Result<Self, SolveError> {
        let at = |i: usize| nodes.get(i).map(|n| n.at);
        let elements: Vec<Element> = beams
            .iter()
            .map(|b| at(b.a).zip(at(b.b)).and_then(|(pa, pb)| Element::new(b, pa, pb)).ok_or(SolveError::Singular))
            .collect::<Result<_, _>>()?;
        let mass: f64 = nodes.iter().map(|n| n.mass.value()).sum();
        let centre =
            if mass > 0.0 { nodes.iter().map(|n| n.at * n.mass.value()).sum::<DVec3>() / mass } else { DVec3::ZERO };
        let mut inertia = DMat3::ZERO;
        for n in &nodes {
            let r = n.at - centre;
            let own = own_inertia(n);
            inertia += own + (DMat3::IDENTITY * r.length_squared() - outer(r, r)) * n.mass.value();
        }
        let unknowns = 6 * nodes.len().saturating_sub(1);
        let lu = if unknowns == 0 {
            None
        } else {
            let mut pairs = Vec::with_capacity(elements.len() * 144);
            let mut joined = Vec::with_capacity(elements.len());
            for e in &elements {
                for (p, q) in [(e.a, e.a), (e.a, e.b), (e.b, e.a), (e.b, e.b)] {
                    if let (Some(fp), Some(fq)) = (first(p), first(q)) {
                        pairs.extend((0..6).flat_map(|i| (0..6).map(move |j| (fp + i, fq + j))));
                    }
                }
                if let (Some(fa), Some(fb)) = (first(e.a), first(e.b)) {
                    joined.push((fa / 6, fb / 6));
                }
            }
            // Ordered node by node, each node's six unknowns together: on plates of 400 to 1,600 nodes, the same fill
            // as a minimum degree over the unknowns, found in 22 ms rather than 1.7 s at 1,600.
            let order = minimum_degree(nodes.len().saturating_sub(1), &joined)
                .into_iter()
                .flat_map(|k| (0..6).map(move |i| 6 * k + i))
                .collect();
            let mut lu = Lu::ordered(order, &pairs);
            for e in &elements {
                for (p, q) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                    let (np, nq) = (if p == 0 { e.a } else { e.b }, if q == 0 { e.a } else { e.b });
                    let (Some(fp), Some(fq)) = (first(np), first(nq)) else { continue };
                    for (bi, row) in e.global(p, q).iter().enumerate() {
                        for (bj, block) in row.iter().enumerate() {
                            for (j, col) in block.to_cols_array_2d().iter().enumerate() {
                                for (i, &v) in col.iter().enumerate() {
                                    lu.add(fp + 3 * bi + i, fq + 3 * bj + j, v);
                                }
                            }
                        }
                    }
                }
            }
            lu.factor()?;
            Some(lu)
        };
        Ok(Self { nodes, elements, mass, centre, inertia, lu })
    }

    /// The node nearest `at` (group frame), the first of any equally near.
    #[must_use]
    pub fn nearest(&self, at: DVec3) -> usize {
        let mut best = (0, f64::INFINITY);
        for (i, n) in self.nodes.iter().enumerate() {
            let d = (n.at - at).length_squared();
            if d < best.1 {
                best = (i, d);
            }
        }
        best.0
    }

    /// A force and moment acting at `at` (group frame), off the parts' centres (a hinge's axle in a wheel's hub, a
    /// drawbar's eye beyond a chassis's edge), spread over the nodes around it as forces with the same resultant and
    /// the same moment about `at`, into `out`. The nodes are those within twice the nearest node's distance; each
    /// takes `F / n` and the moment about their centroid `c` as forces `(J⁻¹ M_c) × ρ_i`, `ρ_i` its offset from `c`
    /// and `J = Σ (|ρ|² I − ρ ρᵀ)` (the interpolation element RBE3 of MSC Nastran, *Quick Reference Guide*, with equal
    /// weights). What the nodes cannot carry as forces (all in a line, about that line) is left at the nearest node
    /// as a moment. Moved to the nearest node alone, a wheel's axle load bent the one weld beside it at 800 times
    /// steel's strength.
    pub fn spread(&self, at: DVec3, force: DVec3, moment: DVec3, out: &mut Vec<Load>) {
        let nearest = self.nearest(at);
        let reach = 4.0 * (self.node_at(nearest) - at).length_squared();
        let near: Vec<usize> = self
            .nodes
            .iter()
            .enumerate()
            .filter(|(i, n)| *i == nearest || (n.at - at).length_squared() <= reach)
            .map(|(i, _)| i)
            .collect();
        let count = near.len().max(1);
        let share = 1.0 / f64::from(u32::try_from(count).unwrap_or(u32::MAX));
        let centroid = near.iter().map(|&i| self.node_at(i)).sum::<DVec3>() * share;
        let about = moment + (at - centroid).cross(force);
        let mut j = DMat3::ZERO;
        for &i in &near {
            let r = self.node_at(i) - centroid;
            j += DMat3::IDENTITY * r.length_squared() - outer(r, r);
        }
        // The rate the nodes' forces turn at: `J⁻¹ M` if `J` is invertible, else the moment's part across their line
        // over the line's stiffness about it.
        let (det, scale) = (j.determinant(), j.to_cols_array().iter().fold(0.0_f64, |m, v| m.max(v.abs())));
        let rate = if det.abs() > 1e-12 * scale * scale * scale {
            j.inverse() * about
        } else {
            // The line's direction, from the nearest node to the picked node farthest from it (any two distinct
            // nodes span it): from the last picked it was zero when the nearest was the last, and the moment along
            // the line was dropped (the round 18 review, finding 4).
            let from = self.node_at(nearest);
            let far = near
                .iter()
                .map(|&i| self.node_at(i) - from)
                .fold(DVec3::ZERO, |a, d| if d.length_squared() > a.length_squared() { d } else { a });
            let axis = far.normalize_or_zero();
            let across = about - axis * about.dot(axis);
            let k = j * across.normalize_or_zero();
            let stiffness = k.dot(across.normalize_or_zero());
            if stiffness > 0.0 { across / stiffness } else { DVec3::ZERO }
        };
        // What the forces carry is `Σ ρ × (ω × ρ) = J ω` exactly; the nearest node takes the rest. Taken as the
        // moment across the line's axis, nodes nearly in a line (tilted 1e-7) left 1e-7 N·m of a unit moment
        // unbalanced (the round 19 review, finding 10).
        let carried = j * rate;
        for &i in &near {
            let r = self.node_at(i) - centroid;
            out.push(Load { node: i, force: force * share + rate.cross(r), moment: DVec3::ZERO });
        }
        out.push(Load { node: nearest, force: DVec3::ZERO, moment: about - carried });
    }

    /// Node `i`'s centre (group frame), or the origin if there is no such node.
    #[must_use]
    pub fn node_at(&self, i: usize) -> DVec3 {
        self.nodes.get(i).map_or(DVec3::ZERO, |n| n.at)
    }

    /// Its beams, in the order they were given (and their loads are returned in).
    #[must_use]
    pub fn beam_count(&self) -> usize {
        self.elements.len()
    }

    /// Beam `i`'s nodes and its section and material.
    #[must_use]
    pub fn beam(&self, i: usize) -> Option<Beam> {
        self.elements.get(i).map(|e| Beam { a: e.a, b: e.b, member: e.member })
    }

    /// A fingerprint of everything the frame's response reads: its nodes' places, masses and inertias (the inertia
    /// relief) and its beams' ends and stiffness blocks (their sections, materials, orientations and lengths), FNV-1a
    /// over their bits. A table keeps its frame's, so a break is refused against another frame (`Influence::cut`).
    /// The sections' areas alone took a rectangle turned a quarter (20 × 40 mm to 40 × 20 mm, one bending stiffness
    /// four times the other) or a stiffer material for the same frame (the round 19 review, finding 9).
    #[must_use]
    pub fn fingerprint(&self) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        let mut eat = |v: u64| {
            for byte in v.to_le_bytes() {
                h = (h ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
            }
        };
        for n in &self.nodes {
            n.at.to_array().into_iter().for_each(|c| eat(c.to_bits()));
            eat(n.mass.value().to_bits());
            n.inertia.iter().for_each(|i| eat(i.value().to_bits()));
        }
        for e in &self.elements {
            eat(u64::try_from(e.a).unwrap_or(u64::MAX));
            eat(u64::try_from(e.b).unwrap_or(u64::MAX));
            for block in [&e.aa, &e.ab, &e.bb] {
                block.iter().flatten().for_each(|m| m.to_cols_array().into_iter().for_each(|c| eat(c.to_bits())));
            }
        }
        h
    }

    /// The number of unknowns stored in the factorisation, for its memory.
    #[must_use]
    pub fn stored(&self) -> usize {
        self.lu.as_ref().map_or(0, Lu::stored)
    }

    /// The rigid acceleration that `loads` and gravity `g` give the frame turning at `omega` (rad/s), group frame.
    #[must_use]
    pub fn relief(&self, loads: &[Load], omega: DVec3, g: DVec3) -> Relief {
        if self.mass <= 0.0 {
            return Relief::default();
        }
        let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
        for l in loads {
            let at = self.nodes.get(l.node).map_or(self.centre, |n| n.at);
            force += l.force;
            moment += l.moment + (at - self.centre).cross(l.force);
        }
        let accel = force / self.mass + g;
        let det = self.inertia.determinant();
        let alpha = if det.abs() > 0.0 && det.is_finite() {
            self.inertia.inverse() * (moment - omega.cross(self.inertia * omega))
        } else {
            DVec3::ZERO
        };
        Relief { accel, alpha }
    }
}

/// A node's own inertia about its centre, group frame.
fn own_inertia(n: &Node) -> DMat3 {
    let [x, y, z] = n.inertia.map(KilogramMetersSquared::value);
    diag(x, y, z)
}

/// `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

mod held;
mod impact;
mod modes;
mod plastic;
mod solve;
mod struts;
pub use held::{EndLoad, held_end_loads};
pub use impact::Impact;
pub use modes::{DAMPING, Mode, Response, StressHistory, Toe};
pub use plastic::{End, Yielded};
pub use solve::Scratch;
pub use struts::{Strut, Struts};
#[cfg(test)]
mod tests;
