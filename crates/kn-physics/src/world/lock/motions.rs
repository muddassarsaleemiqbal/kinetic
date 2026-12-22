//! Which joints move together, and how: the loops' and ratio couplings' Jacobian over a function's joints, and its null
//! space (`together.rs`).

use std::collections::BTreeMap;

use kn_articulation::{JointEntry, JointKind, JointPlace, Parent};
use kn_body::{Place, Pose};
use kn_math::{DVec3, UnionFind};

use crate::world::{JointId, World};

/// The share of the largest pivot below which a row of the Jacobian is taken as one the rows before it say already: a
/// loop closed to a micrometre on a metre's lever is off by 1e-6 of it.
const RANK: f64 = 1e-5;

/// One of a joint's freedoms, world: the joint's place in its set, which of its axes, and the motion.
struct Freedom {
    joint: usize,
    k: usize,
    turns: bool,
    axis: DVec3,
    at: DVec3,
}

impl World {
    /// The joints that move with `joint` through closed loops and ratio couplings, itself among them, in the order of
    /// their making: what [`World::lock_joints`] must lock together. Only itself for one that moves alone; none for one
    /// that is not in a tree or is a weld.
    #[must_use]
    pub fn moves_with(&self, joint: JointId) -> Vec<JointId> {
        let j = self.joint_at(joint);
        let with = self.functions().into_iter().find(|f| f.contains(&j)).unwrap_or_default();
        with.into_iter().map(|j| self.joint_id(j)).collect()
    }

    /// Every set of joints that move together ([`World::moves_with`]), each in the order of their making, by the first
    /// of each.
    #[must_use]
    pub fn moving_together(&self) -> Vec<Vec<JointId>> {
        self.functions().into_iter().map(|f| f.into_iter().map(|j| self.joint_id(j)).collect()).collect()
    }

    /// [`World::moving_together`] by index.
    pub(super) fn functions(&self) -> Vec<Vec<usize>> {
        let mut sets = UnionFind::new(self.joints.len());
        for l in self.joints.iter().filter(|l| l.place == JointPlace::Loop) {
            let path = self.loop_path(l);
            for (a, b) in path.iter().zip(path.iter().skip(1)) {
                sets.join(*a, *b);
            }
        }
        for c in self.couplings.iter().filter(|c| c.compliant.is_none()) {
            for (a, b) in c.terms.iter().zip(c.terms.iter().skip(1)) {
                sets.join(a.0, b.0);
            }
        }
        let mut out: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        let mut first: BTreeMap<usize, usize> = BTreeMap::new();
        for j in (0..self.joints.len()).filter(|&j| self.is_free_joint(j)) {
            let set = *first.entry(sets.find(j)).or_insert(j);
            out.entry(set).or_default().push(j);
        }
        out.into_values().collect()
    }

    /// Whether joint `j` is in a tree and moves, or would if it were not locked.
    fn is_free_joint(&self, j: usize) -> bool {
        self.locks.contains_key(&j)
            || self
                .joints
                .get(j)
                .is_some_and(|e| matches!(e.place, JointPlace::Tree { .. }) && e.desc.kind != JointKind::Fixed)
    }

    /// The joints loop joint `l` closes through: those one of its bodies hangs from and the other does not, that move or
    /// would if they were not locked.
    pub(super) fn loop_path(&self, l: &JointEntry) -> Vec<usize> {
        let (a, b) = (self.up(l.child), self.up(l.parent));
        let own = |x: &[(usize, usize)], y: &[(usize, usize)]| -> Vec<usize> {
            x.iter().filter(|j| !y.contains(j)).map(|j| j.1).collect()
        };
        let mut path = own(&a, &b);
        path.extend(own(&b, &a));
        path.retain(|&j| self.is_free_joint(j));
        path
    }

    /// The joints `body` hangs from, up to its tree's root, each with its tree.
    fn up(&self, body: usize) -> Vec<(usize, usize)> {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return Vec::new() };
        let Some(t) = self.trees.get(tree) else { return Vec::new() };
        let mut out = Vec::new();
        let mut at = Some(link);
        while let Some(l) = at.and_then(|i| t.links.get(i))
            && out.len() < t.links.len()
        {
            out.extend(l.joint.map(|(j, _)| (tree, j)));
            at = match l.parent {
                Parent::Link(p) => Some(p),
                _ => None,
            };
        }
        out
    }

    /// Whether `body` hangs from tree joint `j`.
    fn hangs(&self, body: usize, j: usize) -> bool {
        let Some(JointPlace::Tree { tree, link }) = self.joints.get(j).map(|e| e.place) else { return false };
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree: t, link: l }) if t == tree => {
                l == link || self.trees.get(tree).is_some_and(|tr| tr.above(link, l))
            }
            _ => false,
        }
    }

    /// The motions the loops and ratio couplings leave the joints `set` (sorted) to make together, in radians and metres:
    /// for each joint, its part of each, along or about its frame's axes. `None` for a joint that is not a hinge, slider
    /// or ball inside a tree.
    pub(super) fn motions_of(&self, set: &[usize]) -> Option<Vec<Vec<DVec3>>> {
        let mut free: Vec<Freedom> = Vec::new();
        for (place, &j) in set.iter().enumerate() {
            let e = self.joints.get(j)?;
            let axes: &[DVec3] = match (e.place, e.desc.kind) {
                (JointPlace::Tree { .. }, JointKind::Hinge { .. } | JointKind::Slider { .. }) => &[DVec3::X],
                (JointPlace::Tree { .. }, JointKind::Ball) => &[DVec3::X, DVec3::Y, DVec3::Z],
                _ => return None,
            };
            let turns = !matches!(e.desc.kind, JointKind::Slider { .. });
            // On the child's side, where the joint's load is read (`readout.rs`).
            let frame = self.pose_of(e.child).compose(&Pose::new(e.desc.anchor_child, e.desc.frame_child));
            let at = frame.position;
            free.extend(axes.iter().enumerate().map(|(k, &a)| Freedom {
                joint: place,
                k,
                turns,
                axis: frame.rotation * a,
                at,
            }));
        }
        let mut rows: Vec<Vec<f64>> = Vec::new();
        for l in self.joints.iter().filter(|l| l.place == JointPlace::Loop) {
            if self.loop_path(l).iter().any(|j| set.binary_search(j).is_ok()) {
                self.loop_jacobian(l, set, &free, &mut rows);
            }
        }
        for c in self.couplings.iter().filter(|c| c.compliant.is_none()) {
            let ratio = |f: &Freedom| {
                let of = set.get(f.joint);
                c.terms.iter().find(|t| Some(&t.0) == of).map_or(0.0, |t| t.1)
            };
            let row: Vec<f64> = free.iter().map(ratio).collect();
            let size = row.iter().fold(0.0, |s, x| kn_math::det::max(s, x.abs()));
            if size > 0.0 {
                rows.push(row.iter().map(|x| x / size).collect());
            }
        }
        let motions = null_space(rows, free.len());
        let mut out = vec![vec![DVec3::ZERO; motions.len()]; set.len()];
        for (m, motion) in motions.iter().enumerate() {
            for (f, &x) in free.iter().zip(motion) {
                let axis = [DVec3::X, DVec3::Y, DVec3::Z].get(f.k).copied().unwrap_or(DVec3::ZERO);
                *out.get_mut(f.joint)?.get_mut(m)? += axis * x;
            }
        }
        Some(out)
    }

    /// Loop joint `l`'s rows over the freedoms `free` of the joints `set`: its anchors' relative velocity, and its
    /// frames' relative turning about the axes it holds.
    fn loop_jacobian(&self, l: &JointEntry, set: &[usize], free: &[Freedom], rows: &mut Vec<Vec<f64>>) {
        let at = self.pose_of(l.child).transform_point(l.desc.anchor_child);
        // The loop's child side moves with the joints it hangs from, its parent side with those it does.
        let signs: Vec<f64> = set
            .iter()
            .map(|&j| f64::from(u8::from(self.hangs(l.child, j))) - f64::from(u8::from(self.hangs(l.parent, j))))
            .collect();
        let columns: Vec<(DVec3, DVec3)> = free
            .iter()
            .map(|f| {
                let axis = f.axis * signs.get(f.joint).copied().unwrap_or(0.0);
                if f.turns { (axis.cross(at - f.at), axis) } else { (axis, DVec3::ZERO) }
            })
            .collect();
        let frame = self.pose_of(l.parent).rotation * l.desc.frame_parent;
        let held: &[DVec3] = match l.desc.kind {
            JointKind::Fixed => &[DVec3::X, DVec3::Y, DVec3::Z],
            JointKind::Hinge { .. } | JointKind::Pin { .. } => &[DVec3::Y, DVec3::Z],
            _ => &[],
        };
        rows.extend([DVec3::X, DVec3::Y, DVec3::Z].iter().map(|e| columns.iter().map(|c| c.0.dot(*e)).collect()));
        rows.extend(held.iter().map(|&e| columns.iter().map(|c| c.1.dot(frame * e)).collect()));
    }
}

/// The motions `δq` over `n` freedoms with `rows · δq = 0`, one for each freedom the rows leave, its largest part 1. By
/// Gauss-Jordan elimination with full pivoting (Golub and Van Loan, *Matrix Computations*, 4th ed., 2013, section 3.4).
fn null_space(mut rows: Vec<Vec<f64>>, n: usize) -> Vec<Vec<f64>> {
    let mut pivots: Vec<usize> = Vec::new();
    let mut first = 0.0;
    while pivots.len() < n.min(rows.len()) {
        let step = pivots.len();
        let mut best = (step, 0, 0.0);
        for (r, row) in rows.iter().enumerate().skip(step) {
            for (c, x) in row.iter().enumerate().filter(|(c, _)| !pivots.contains(c)) {
                if x.abs() > best.2 {
                    best = (r, c, x.abs());
                }
            }
        }
        let (r, c, size) = best;
        if step == 0 {
            first = size;
        }
        if size <= RANK * first {
            break;
        }
        rows.swap(step, r);
        let Some(pivot) = rows.get(step).cloned() else { break };
        let p = pivot.get(c).copied().unwrap_or(f64::NAN);
        for (k, row) in rows.iter_mut().enumerate() {
            let f = if k == step { 0.0 } else { row.get(c).copied().unwrap_or(0.0) / p };
            if f != 0.0 {
                row.iter_mut().zip(&pivot).for_each(|(x, y)| *x -= f * y);
            }
        }
        pivots.push(c);
    }
    (0..n)
        .filter(|c| !pivots.contains(c))
        .map(|free| {
            let mut out = vec![0.0; n];
            for (row, &c) in rows.iter().zip(&pivots) {
                let at = |k: usize| row.get(k).copied().unwrap_or(0.0);
                if let Some(x) = out.get_mut(c) {
                    *x = -at(free) / at(c);
                }
            }
            if let Some(x) = out.get_mut(free) {
                *x = 1.0;
            }
            let most = out.iter().fold(0.0, |s, x| kn_math::det::max(s, x.abs()));
            out.into_iter().map(|x| x / most).collect()
        })
        .collect()
}
