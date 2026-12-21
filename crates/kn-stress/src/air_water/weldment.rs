//! A ship's parts welded together, and the rigid groups they make: the groups found by union-find over the unbroken
//! welds (`kn_math::UnionFind`, whose sets are named by their lowest member, so the groups come out the same
//! whatever order the welds are walked in), each group's mass, centre of mass and inertia.
//!
//! The parts are point masses on a lattice: a group's inertia is their summed `m r²` about its centre along the
//! body's axes, its products of inertia left out (a hull symmetric about its centreline has none across it, and the
//! superstructure's along the length are small beside the hull's moments).

use kn_math::{DVec3, UnionFind};

/// A part: its centre in the hull's frame, m, and its mass, kg.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Part {
    /// Its centre.
    pub at: DVec3,
    /// Its mass.
    pub mass: f64,
}

/// A weld between two parts, by their indices, and whether it is broken.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Weld {
    /// One part.
    pub a: usize,
    /// The other.
    pub b: usize,
    /// Whether it has broken.
    pub broken: bool,
}

/// One rigid group: its parts, its mass, its centre of mass and its moments of inertia about it along x, y and z.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Group {
    /// Its parts' indices, lowest first.
    pub parts: Vec<usize>,
    /// Its mass, kg.
    pub mass: f64,
    /// Its centre of mass, m.
    pub centre: DVec3,
    /// Its moments of inertia about its centre, kg·m².
    pub inertia: [f64; 3],
}

/// Parts and the welds between them.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Weldment {
    /// The parts.
    pub parts: Vec<Part>,
    /// The welds.
    pub welds: Vec<Weld>,
    sets: UnionFind,
}

impl Weldment {
    /// Fills the box from `lo` to `hi` with a lattice of `counts` parts along x, y and z weighing `mass` in all, each
    /// welded to its neighbours along the three axes; the new parts' indices.
    pub fn lattice(&mut self, (lo, hi): (DVec3, DVec3), counts: [usize; 3], mass: f64) -> core::ops::Range<usize> {
        let [nx, ny, nz] = counts.map(|c| c.max(1));
        let start = self.parts.len();
        let each = mass / f64::from(u32::try_from(nx * ny * nz).unwrap_or(u32::MAX));
        let span = hi - lo;
        let fraction = |i: usize, n: usize| {
            (f64::from(u32::try_from(i).unwrap_or(0)) + 0.5) / f64::from(u32::try_from(n).unwrap_or(1))
        };
        let index = |i: usize, j: usize, k: usize| start + (k * ny + j) * nx + i;
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let at = lo + span * DVec3::new(fraction(i, nx), fraction(j, ny), fraction(k, nz));
                    self.parts.push(Part { at, mass: each });
                    if i > 0 {
                        self.weld(index(i - 1, j, k), index(i, j, k));
                    }
                    if j > 0 {
                        self.weld(index(i, j - 1, k), index(i, j, k));
                    }
                    if k > 0 {
                        self.weld(index(i, j, k - 1), index(i, j, k));
                    }
                }
            }
        }
        start..self.parts.len()
    }

    /// Welds parts `a` and `b`.
    pub fn weld(&mut self, a: usize, b: usize) {
        self.welds.push(Weld { a, b, broken: false });
    }

    /// Breaks every weld for which `breaks` is true; how many broke.
    pub fn break_where(&mut self, breaks: impl Fn(&Weld) -> bool) -> usize {
        let mut count = 0;
        for w in &mut self.welds {
            if !w.broken && breaks(w) {
                w.broken = true;
                count += 1;
            }
        }
        count
    }

    /// The rigid groups the unbroken welds make, in order of their lowest part.
    pub fn groups(&mut self) -> Vec<Group> {
        let n = self.parts.len();
        self.sets.reset(n);
        for w in self.welds.iter().filter(|w| !w.broken) {
            self.sets.join(w.a, w.b);
        }
        let mut slot = vec![usize::MAX; n];
        let mut groups: Vec<Group> = Vec::new();
        for p in 0..n {
            let root = self.sets.find(p);
            let Some(&known) = slot.get(root) else { continue };
            let g = if known == usize::MAX {
                groups.push(Group::default());
                let at = groups.len() - 1;
                if let Some(s) = slot.get_mut(root) {
                    *s = at;
                }
                at
            } else {
                known
            };
            let (Some(group), Some(part)) = (groups.get_mut(g), self.parts.get(p)) else { continue };
            group.parts.push(p);
            group.mass += part.mass;
            group.centre += part.at * part.mass;
        }
        for group in &mut groups {
            group.centre /= group.mass.max(f64::MIN_POSITIVE);
            let mut inertia = [0.0; 3];
            for part in group.parts.iter().filter_map(|&p| self.parts.get(p)) {
                let r = part.at - group.centre;
                let [x, y, z] = inertia;
                inertia = [
                    x + part.mass * (r.y * r.y + r.z * r.z),
                    y + part.mass * (r.x * r.x + r.z * r.z),
                    z + part.mass * (r.x * r.x + r.y * r.y),
                ];
            }
            group.inertia = inertia;
        }
        groups
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 2 × 1 × 1 lattice of 1 kg parts 1 m apart: one group, its centre between them, `I_y = I_z = 2 · 1 · 0.5²`.
    /// Breaking its weld gives two groups of one part each.
    #[test]
    fn pair_splits() {
        let mut w = Weldment::default();
        let _ = w.lattice((DVec3::ZERO, DVec3::new(2.0, 1.0, 1.0)), [2, 1, 1], 2.0);
        let one = w.groups();
        assert_eq!(one.len(), 1);
        let g = one.first().cloned().unwrap_or_default();
        assert!((g.centre - DVec3::new(1.0, 0.5, 0.5)).length() < 1e-12);
        assert!(g.inertia[0].abs() < 1e-12 && (g.inertia[1] - 0.5).abs() < 1e-12 && (g.inertia[2] - 0.5).abs() < 1e-12);
        assert_eq!(w.break_where(|_| true), 1);
        assert_eq!(w.groups().len(), 2);
    }
}
