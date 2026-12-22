//! A frame's lowest elastic modes, for its response in time (`damage-wear-structure.md` §7.2 (2), #59).
//!
//! The group is a free body, so its modes are the free-free ones: `K φ = ω² M φ` with `M` the parts' lumped masses
//! and own inertias, `φ` mass-orthogonal to the six rigid motions. They are found by subspace iteration on the
//! free-free flexibility (Bathe, *Finite Element Procedures*, 2nd ed., 2014, §11.6): each iterate `M x` is applied as
//! loads, balanced by inertia relief as every solve here is, solved on the held factor, and its rigid part (in the
//! mass's measure) taken away. That is the flexibility of the free body on balanced loads (the inertia-relief
//! flexibility of Craig & Kurdila, *Fundamentals of Structural Dynamics*, 2nd ed., 2006, §17.4), so the held node
//! changes nothing. Each mode keeps its shape and the member loads its shape gives, so its response adds to a check
//! as one more column.

use kn_math::{DMat3, DVec3};
use kn_units::RadiansPerSecond;

use super::solve::WIDTH;
use super::{Frame, Load, Scratch, first, outer, own_inertia};
use crate::JointLoad;

mod dense;
mod history;
mod response;
#[cfg(test)]
mod tests;

pub use history::{StressHistory, Toe};
pub use response::{DAMPING, Response};

/// Iterations at most; a mode settles in a few tens on frames of a few hundred parts.
const ITERATIONS: usize = 200;
/// The relative change in the wanted eigenvalues between iterations at which they are settled.
const SETTLED: f64 = 1e-12;
/// Extra vectors iterated with the wanted ones, which speed the iteration (Bathe §11.6.3 takes `min(2q, q + 8)`).
const EXTRA: usize = 4;

/// A node's displacement and rotation.
type Motion = (DVec3, DVec3);

/// One elastic mode of a free frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Mode {
    /// Its natural frequency (rad/s).
    omega: f64,
    /// Each node's displacement and rotation, mass-normal (`φᵀ M φ = 1`).
    shape: Vec<Motion>,
    /// Each beam's load at its middle (its own frame) when the frame is displaced in the shape.
    members: Vec<JointLoad>,
    /// Its force from the frame turning at `ω`, `ωᵀ Q ω`: the parts' centrifugal forces and their own gyroscopic
    /// moments, which are mass-proportional but no rigid motion's.
    spin: DMat3,
}

impl Mode {
    /// Its natural frequency.
    #[must_use]
    pub fn omega(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.omega)
    }

    /// Node `i`'s displacement and rotation in the shape, mass-normal; zero past the nodes.
    #[must_use]
    pub fn shape(&self, i: usize) -> Motion {
        self.shape.get(i).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO))
    }

    /// Each beam's load at its middle when the frame is displaced in the shape, in the frame's order.
    #[must_use]
    pub fn members(&self) -> &[JointLoad] {
        &self.members
    }

    /// Its modal force from `loads` (group frame) on the frame turning at `omega` (rad/s, group frame): the work they
    /// and the turning's inertial loads do on the shape. Gravity and the rigid acceleration's inertial loads do none,
    /// being the mass times rigid motions the shape is orthogonal to.
    #[must_use]
    pub fn force(&self, loads: &[Load], omega: DVec3) -> f64 {
        let applied: f64 = loads
            .iter()
            .map(|l| {
                let (u, t) = self.shape(l.node);
                l.force.dot(u) + l.moment.dot(t)
            })
            .sum();
        applied + self.turning(omega)
    }

    /// Its modal force from the frame turning at `omega` alone, `ωᵀ Q ω`.
    #[must_use]
    pub fn turning(&self, omega: DVec3) -> f64 {
        omega.dot(self.spin * omega)
    }
}

impl Frame {
    /// Its `count` lowest elastic modes, ascending (fewer if the frame has fewer, or the iteration fails), at most
    /// [`WIDTH`] − 4 of them.
    #[must_use]
    pub fn modes(&self, count: usize, scratch: &mut Scratch) -> Vec<Mode> {
        let unknowns = 6 * self.nodes.len().saturating_sub(1);
        let count = count.min(WIDTH - EXTRA).min(unknowns);
        let size = (count + EXTRA).min(unknowns);
        if count == 0 || self.lu.is_none() {
            return Vec::new();
        }
        let mut x: Vec<Vec<Motion>> = (0..size).map(|j| self.start(j)).collect();
        let mut last: Vec<f64> = Vec::new();
        let mut values = Vec::new();
        for _ in 0..ITERATIONS {
            let Some(y) = self.flexibility(&x, scratch) else { return Vec::new() };
            let (mut k, mut m) = (dense::Square::zero(size), dense::Square::zero(size));
            for (i, yi) in y.iter().enumerate() {
                for (j, (xj, yj)) in x.iter().zip(&y).enumerate() {
                    k.set(i, j, self.mass_dot(yi, xj));
                    m.set(i, j, self.mass_dot(yi, yj));
                }
            }
            // `yᵢᵀ M xⱼ` is `yᵢᵀ K yⱼ` (the flexibility's `K y = M x`), symmetric but for rounding.
            for i in 0..size {
                for j in i + 1..size {
                    let mean = 0.5 * (k.at(i, j) + k.at(j, i));
                    k.set(i, j, mean);
                    k.set(j, i, mean);
                }
            }
            let Some((lambda, z)) = dense::general(&k, &m) else { return Vec::new() };
            x = (0..size)
                .map(|c| {
                    let mut v = vec![(DVec3::ZERO, DVec3::ZERO); self.nodes.len()];
                    for (r, yr) in y.iter().enumerate() {
                        let f = z.at(r, c);
                        for ((u, t), (yu, yt)) in v.iter_mut().zip(yr) {
                            *u += *yu * f;
                            *t += *yt * f;
                        }
                    }
                    v
                })
                .collect();
            let settled = lambda.len() == last.len()
                && lambda.iter().zip(&last).take(count).all(|(a, b)| (a - b).abs() <= SETTLED * a.abs());
            last.clone_from(&lambda);
            values = lambda;
            if settled {
                break;
            }
        }
        x.into_iter()
            .zip(values)
            .take(count)
            .filter(|(_, l)| *l > 0.0 && l.is_finite())
            .map(|(shape, l)| {
                let members = self.elements.iter().map(|e| e.middle(at(&shape, e.a), at(&shape, e.b))).collect();
                let spin = self.spin(&shape);
                Mode { omega: l.sqrt(), shape, members, spin }
            })
            .collect()
    }

    /// Starting vector `j`: a fixed scatter over every node's motions (any vector with a part in each wanted mode
    /// will do; this one is the same on every machine).
    fn start(&self, j: usize) -> Vec<Motion> {
        // SplitMix64 (Steele, Lea & Flood, *Fast splittable pseudorandom number generators*, OOPSLA 2014) on the
        // node, the component and the vector.
        let value = |i: usize, c: u64| {
            let (i, j) = (u64::try_from(i).unwrap_or(0), u64::try_from(j).unwrap_or(0));
            let mut z =
                (i.wrapping_mul(6).wrapping_add(c).wrapping_mul(8).wrapping_add(j)).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            f64::from(u32::try_from(z >> 32).unwrap_or(0)) / 4_294_967_296.0 - 0.5
        };
        (0..self.nodes.len())
            .map(|i| {
                (DVec3::new(value(i, 0), value(i, 1), value(i, 2)), DVec3::new(value(i, 3), value(i, 4), value(i, 5)))
            })
            .collect()
    }

    /// The free-free flexibility applied to `M x` for each `x` (at most [`WIDTH`]): the elastic displacements the
    /// inertial loads `M x` give, balanced by inertia relief, their rigid part taken away.
    fn flexibility(&self, xs: &[Vec<Motion>], scratch: &mut Scratch) -> Option<Vec<Vec<Motion>>> {
        let lu = self.lu.as_ref()?;
        let (rhs, y) = &mut scratch.wide;
        rhs.clear();
        rhs.resize(6 * self.nodes.len().saturating_sub(1), [0.0; WIDTH]);
        for (j, x) in xs.iter().enumerate().take(WIDTH) {
            let loads: Vec<Load> = self
                .nodes
                .iter()
                .zip(x)
                .enumerate()
                .map(|(i, (n, &(u, t)))| Load { node: i, force: u * n.mass.value(), moment: own_inertia(n) * t })
                .collect();
            self.load(&loads, (DVec3::ZERO, DVec3::ZERO), j, rhs);
        }
        lu.solve_block(rhs, y);
        let out = (0..xs.len().min(WIDTH))
            .map(|j| {
                let read = |k: usize| rhs.get(k).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
                let u: Vec<Motion> = (0..self.nodes.len())
                    .map(|i| match first(i) {
                        Some(k) => (
                            DVec3::new(read(k), read(k + 1), read(k + 2)),
                            DVec3::new(read(k + 3), read(k + 4), read(k + 5)),
                        ),
                        None => (DVec3::ZERO, DVec3::ZERO),
                    })
                    .collect();
                self.elastic(u)
            })
            .collect();
        Some(out)
    }

    /// `u` less its rigid part in the mass's measure: the translation of its centre of mass and the rotation of its
    /// angular momentum about it, `Φ (Φᵀ M Φ)⁻¹ Φᵀ M u`.
    fn elastic(&self, mut u: Vec<Motion>) -> Vec<Motion> {
        if self.mass <= 0.0 {
            return u;
        }
        let (mut linear, mut angular) = (DVec3::ZERO, DVec3::ZERO);
        for (n, &(d, t)) in self.nodes.iter().zip(&u) {
            let m = n.mass.value();
            linear += d * m;
            angular += (n.at - self.centre).cross(d * m) + own_inertia(n) * t;
        }
        let shift = linear / self.mass;
        let det = self.inertia.determinant();
        let turn = if det.abs() > 0.0 && det.is_finite() { self.inertia.inverse() * angular } else { DVec3::ZERO };
        for (n, (d, t)) in self.nodes.iter().zip(&mut u) {
            *d -= shift + turn.cross(n.at - self.centre);
            *t -= turn;
        }
        u
    }

    /// `Q` of a mode of `shape` ([`Mode::turning`]): each part's centrifugal force `−m ω × (ω × r)` does
    /// `−m ((φ·ω)(ω·r) − ω² φ·r)` on it, so `tr(A) I − A` with `A = Σ m φ rᵀ`; its gyroscopic moment `−ω × (D ω)`
    /// does `−ωᵀ G ω` on its turn `θ`, with `G`'s column `c` being `D_c (e_c × θ)`.
    fn spin(&self, shape: &[Motion]) -> DMat3 {
        let (mut a, mut g) = (DMat3::ZERO, DMat3::ZERO);
        for (n, &(u, t)) in self.nodes.iter().zip(shape) {
            a += outer(u, n.at - self.centre) * n.mass.value();
            let d = own_inertia(n);
            g += DMat3::from_cols(
                DVec3::X.cross(t) * d.x_axis.x,
                DVec3::Y.cross(t) * d.y_axis.y,
                DVec3::Z.cross(t) * d.z_axis.z,
            );
        }
        DMat3::IDENTITY * (a.x_axis.x + a.y_axis.y + a.z_axis.z) - a - g
    }

    /// `aᵀ M b`.
    fn mass_dot(&self, a: &[Motion], b: &[Motion]) -> f64 {
        self.nodes
            .iter()
            .zip(a.iter().zip(b))
            .map(|(n, ((ua, ta), (ub, tb)))| n.mass.value() * ua.dot(*ub) + ta.dot(own_inertia(n) * *tb))
            .sum()
    }
}

/// Node `i`'s motion in `shape`, zero past it.
fn at(shape: &[Motion], i: usize) -> Motion {
    shape.get(i).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO))
}
