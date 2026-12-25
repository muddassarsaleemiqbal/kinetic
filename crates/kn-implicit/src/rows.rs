//! A row group: up to six rows over up to six bodies, each row's Jacobian, its SPOOK compliance and right side.
//! Built by each feature: joints (`joint`), couplings (`coupling`), contacts (`contact`), a caller's
//! own (`external`).

mod contact;
mod coupling;
mod external;
mod joint;
mod stand;

pub(crate) use contact::{Contact, State, Surface, find_contacts, rims};
pub(crate) use coupling::coupling_rows;
pub(crate) use external::{Few, Joints, Unit};
pub(crate) use joint::{Frames, Joint, bends, joint_rows};
pub(crate) use stand::Stand;

use kn_math::DVec3;

use crate::body::Body;

/// Most rows in a group.
pub(crate) const ROWS: usize = 6;
/// Most bodies a group joins.
pub(crate) const BODIES: usize = 6;
/// A row that is off: its impulse is held near zero.
pub(crate) const OFF: f64 = 1e30;

/// A row group.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Rows {
    /// The bodies it joins, by body index (static bodies left out).
    pub bodies: [usize; BODIES],
    /// How many.
    pub nb: usize,
    /// Its rows.
    pub n: usize,
    /// The rows' Jacobians on each body: linear then angular, world. Body by body, so that a joint's lie together at the start, a
    /// third of the whole, and nothing of the rest is read on the way through a machine's rows.
    pub jac: [[[f64; 6]; ROWS]; BODIES],
    /// Each row's `Σ`.
    pub sigma: [f64; ROWS],
    /// Each row's right side.
    pub rhs: [f64; ROWS],
}

impl Rows {
    /// An empty group over `bodies` (statics left out by the caller) with `n` rows.
    pub(crate) fn new(bodies: &[usize], n: usize) -> Self {
        let mut b = [0; BODIES];
        for (slot, &i) in b.iter_mut().zip(bodies) {
            *slot = i;
        }
        Self {
            bodies: b,
            nb: bodies.len().min(BODIES),
            n,
            jac: [[[0.0; 6]; ROWS]; BODIES],
            sigma: [OFF; ROWS],
            rhs: [0.0; ROWS],
        }
    }

    /// Every row back to empty and off, its bodies kept.
    pub(crate) fn clear(&mut self) {
        // Only its own rows' slots of the bodies it joins: nothing writes the other slots (`add` finds a slot among
        // them) or the rows past `n` (every feature fills the rows it was made with), so they stay as `new` left them.
        for rows in self.jac.iter_mut().take(self.nb) {
            for j in rows.iter_mut().take(self.n) {
                *j = [0.0; 6];
            }
        }
        for (s, b) in self.sigma.iter_mut().zip(self.rhs.iter_mut()).take(self.n) {
            *s = OFF;
            *b = 0.0;
        }
    }

    /// The body slot of body `i`, if the group joins it.
    pub(crate) fn slot(&self, i: usize) -> Option<usize> {
        self.bodies.iter().take(self.nb).position(|&b| b == i)
    }

    /// Adds `lin, ang` to row `r`'s Jacobian on body `i` (nothing for a body the group does not join).
    pub(crate) fn add(&mut self, r: usize, i: usize, lin: DVec3, ang: DVec3) {
        let Some(s) = self.slot(i) else { return };
        if let Some(j) = self.jac.get_mut(s).and_then(|rows| rows.get_mut(r)) {
            let [a, b, c, d, e, f] = j;
            *a += lin.x;
            *b += lin.y;
            *c += lin.z;
            *d += ang.x;
            *e += ang.y;
            *f += ang.z;
        }
    }

    /// Row `r`'s Jacobian on each of the bodies it joins, with that body.
    pub(crate) fn row(&self, r: usize) -> impl Iterator<Item = (&[f64; 6], usize)> {
        self.jac.iter().zip(&self.bodies).take(self.nb).filter_map(move |(rows, &i)| rows.get(r).map(|j| (j, i)))
    }

    /// Row `r`'s rate `G v` at the bodies' velocities.
    pub(crate) fn rate(&self, r: usize, bodies: &[Body]) -> f64 {
        self.row(r).filter_map(|(j, i)| bodies.get(i).map(|b| (j, b))).map(|(j, b)| dot6(j, b.v, b.w)).sum()
    }

    /// Row `r` as SPOOK's row of compliance `eps` and damping time `tau` at violation `g`, step `h`.
    pub(crate) fn spook(&mut self, r: usize, g: f64, eps: f64, tau: f64, h: f64, bodies: &[Body]) {
        let spook = Spook::new(eps, tau, h);
        self.set(r, spook.sigma, spook.target(g, self.rate(r, bodies)));
    }

    /// Row `r` as a pure damper of `c` over a step of `h`, `late` of it at the rate the step ends with, which moves at `gv` as the step
    /// begins.
    pub(crate) fn damper(&mut self, r: usize, (c, late): (f64, f64), h: f64, gv: f64) {
        self.set(r, 1.0 / (h * c * late), -(1.0 - late) / late * gv);
    }

    /// Row `r` off.
    pub(crate) fn off(&mut self, r: usize) {
        self.set(r, OFF, 0.0);
    }

    /// Row `r`'s `Σ` and right side.
    pub(crate) fn set(&mut self, r: usize, sigma: f64, rhs: f64) {
        if let (Some(s), Some(b)) = (self.sigma.get_mut(r), self.rhs.get_mut(r)) {
            *s = sigma;
            *b = rhs;
        }
    }
}

/// How much of a damper's rate over a step is the one it ends with, the rest the one it began with: `(1 + a) / (2 + a)`, where `a`
/// is the damper times the step over the mass it moves.
///
/// Taken whole at the step's end, a damper `c` acts as `h c / 2` more mass, which the step's places never carry: at 30 steps a
/// second a car's four pushed as 170 kg would, and it pitched a fifth less than at 240. Half of each rate is free of
/// that and lets a strong damper throw its load to and fro. By this share what alone it slows keeps `1 / (1 + a + a² / 2)` of
/// its speed, Padé's (0, 2) approximant of `e⁻ᵃ`: true to the second order, and never past rest (Hairer and Wanner,
/// *Solving Ordinary Differential Equations II*, 1996, §IV.3).
pub(crate) const fn late(a: f64) -> f64 {
    (1.0 + a) / (2.0 + a)
}

/// A damper `c` and a drive's `fall` as one: how much of the two is at the rate the step ends with, a unit of impulse moving their bodies
/// by `moves` and the step being `h`. A drive's line is what its network or its engine says it gives at the rate the step ends
/// with, by which it then counts what it gave and took: taken at any other, a motor's books and a pump's would not be the machine's.
pub(crate) fn late_of((c, fall): (f64, f64), moves: f64, h: f64) -> f64 {
    if fall > 0.0 { (c * late(h * c * moves) + fall) / (c + fall) } else { late(h * c * moves) }
}

/// SPOOK's constants for a compliance `eps`, a damping time `tau` and a step `h`, the same for every row held so.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Spook {
    pub sigma: f64,
    ups: f64,
    /// The share of the row's rate it keeps: `ups`, less what a damper is early.
    keeps: f64,
    h: f64,
}

impl Spook {
    pub(crate) fn new(eps: f64, tau: f64, h: f64) -> Self {
        let ups = 1.0 / (1.0 + 4.0 * tau / h);
        Self { sigma: 4.0 * ups * eps / (h * h), ups, keeps: ups, h }
    }

    /// The same with a damper of time `drag` beside the row's own, [`late`] of it at the rate the step ends with.
    pub(crate) fn damped(eps: f64, tau: f64, (drag, late): (f64, f64), h: f64) -> Self {
        let held = Self::new(eps, tau + late * drag, h);
        Self { keeps: held.ups * (1.0 - 4.0 * (1.0 - late) * drag / h), ..held }
    }

    /// The right side of a row at violation `g` moving at `gv`.
    pub(crate) fn target(&self, g: f64, gv: f64) -> f64 {
        -4.0 / self.h * self.ups * g + self.keeps * gv
    }

    /// The right side of a row at violation `g` aiming at no motion along it, its drift alone taken out. Static friction
    /// holds the relative velocity at zero (Stewart & Trinkle, "An implicit time-stepping scheme for rigid body
    /// dynamics with inelastic collisions and Coulomb friction", IJNME 39, 1996), so a sticking row keeps none of the
    /// motion it had.
    pub(crate) fn still(&self, g: f64) -> f64 {
        -4.0 / self.h * self.ups * g
    }
}

/// `j · (v, w)`.
pub(crate) fn dot6(j: &[f64; 6], v: DVec3, w: DVec3) -> f64 {
    let [a, b, c, d, e, f] = *j;
    a * v.x + b * v.y + c * v.z + d * w.x + e * w.y + f * w.z
}
