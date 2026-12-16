//! A row group: up to six rows over up to six bodies, each row's Jacobian, its SPOOK compliance and right side.
//! Built by each feature: joints (`joint`), couplings (`coupling`), contacts (`contact`).

mod contact;
mod coupling;
mod joint;

pub(crate) use contact::{Contact, State, Surface, find_contacts};
pub(crate) use coupling::coupling_rows;
pub(crate) use joint::{Joint, joint_rows};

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
    /// Each row's Jacobian on each body: linear then angular, world.
    pub jac: [[[f64; 6]; BODIES]; ROWS],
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
            jac: [[[0.0; 6]; BODIES]; ROWS],
            sigma: [OFF; ROWS],
            rhs: [0.0; ROWS],
        }
    }

    /// Every row back to empty and off, its bodies kept.
    pub(crate) fn clear(&mut self) {
        // Only its own rows' slots of the bodies it joins: nothing writes the other slots (`add` finds a slot among
        // them) or the rows past `n` (every feature fills the rows it was made with), so they stay as `new` left them.
        for row in self.jac.iter_mut().take(self.n) {
            for j in row.iter_mut().take(self.nb) {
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
        if let Some(j) = self.jac.get_mut(r).and_then(|row| row.get_mut(s)) {
            let [a, b, c, d, e, f] = j;
            *a += lin.x;
            *b += lin.y;
            *c += lin.z;
            *d += ang.x;
            *e += ang.y;
            *f += ang.z;
        }
    }

    /// Row `r`'s rate `G v` at the bodies' velocities.
    pub(crate) fn rate(&self, r: usize, bodies: &[Body]) -> f64 {
        let Some(row) = self.jac.get(r) else { return 0.0 };
        row.iter()
            .zip(&self.bodies)
            .take(self.nb)
            .filter_map(|(j, &i)| bodies.get(i).map(|b| (j, b)))
            .map(|(j, b)| dot6(j, b.v, b.w))
            .sum()
    }

    /// Row `r` as SPOOK's row of compliance `eps` and damping time `tau` at violation `g`, step `h`.
    pub(crate) fn spook(&mut self, r: usize, g: f64, eps: f64, tau: f64, h: f64, bodies: &[Body]) {
        let gv = self.rate(r, bodies);
        let ups = 1.0 / (1.0 + 4.0 * tau / h);
        self.set(r, 4.0 * ups * eps / (h * h), -4.0 / h * ups * g + ups * gv);
    }

    /// Row `r` as SPOOK's row holding still: compliance `eps`, damping time `tau`, violation `g`, step `h`, as
    /// [`spook`](Self::spook) but aiming at no motion along it, its drift `g` alone taken out. Static friction holds
    /// the relative velocity at zero (Stewart & Trinkle, "An implicit time-stepping scheme for rigid body dynamics with
    /// inelastic collisions and Coulomb friction", IJNME 39, 1996), so a sticking row keeps none of the motion it had.
    pub(crate) fn hold(&mut self, r: usize, g: f64, eps: f64, tau: f64, h: f64) {
        let ups = 1.0 / (1.0 + 4.0 * tau / h);
        self.set(r, 4.0 * ups * eps / (h * h), -4.0 / h * ups * g);
    }

    /// Row `r`'s right side: for a held row, the rate it moves at, its compliance aside.
    pub(crate) fn target(&self, r: usize) -> f64 {
        self.rhs.get(r).copied().unwrap_or(0.0)
    }

    /// Takes `c / 2 · h` from row `r`'s right side: `c` is its violation's second derivative from the bodies'
    /// spins at fixed velocity, which a step's move would otherwise add as drift of `c h² / 2`.
    pub(crate) fn curve(&mut self, r: usize, c: f64, h: f64) {
        if let Some(b) = self.rhs.get_mut(r) {
            *b -= 0.5 * h * c;
        }
    }

    /// Row `r` as a pure damper of `c` (its impulse `−h c G v⁺`).
    pub(crate) fn damper(&mut self, r: usize, c: f64, h: f64) {
        self.set(r, 1.0 / (h * c), 0.0);
    }

    /// Row `r` off.
    pub(crate) fn off(&mut self, r: usize) {
        self.set(r, OFF, 0.0);
    }

    fn set(&mut self, r: usize, sigma: f64, rhs: f64) {
        if let (Some(s), Some(b)) = (self.sigma.get_mut(r), self.rhs.get_mut(r)) {
            *s = sigma;
            *b = rhs;
        }
    }
}

/// `j · (v, w)`.
pub(crate) fn dot6(j: &[f64; 6], v: DVec3, w: DVec3) -> f64 {
    let [a, b, c, d, e, f] = *j;
    a * v.x + b * v.y + c * v.z + d * w.x + e * w.y + f * w.z
}
