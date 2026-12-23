//! Blades that are not alike (`docs/catalogue/aero.md`, `rotor_blade`: "track and balance errors vibrate the airframe at 1/rev").
//!
//! No two blades are. A mechanic brings them alike at two places: the pitch link and trim tab, which set how high a blade flies, its
//! **track**, and the weights in its tip, which set how hard it pulls, its **balance**. A blade with more pitch than the others lifts more and
//! goes round above them, and its lift, off to one side, goes round with it; a blade heavier by `w` at its tip pulls the hub out along itself by
//! `w R Ω²`. Both shake the hub once a turn, the one up and over and the other sideways.

#[cfg(test)]
mod tests;

use core::f64::consts::TAU;

use kn_math::{DVec3, det};
use kn_units::{Kilograms, Radians};

use super::{Rotor, State};

/// How a blade is set apart from the others.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BladeSet {
    /// Its pitch over theirs: its link's length and its tab.
    pub pitch: Radians,
    /// Its weight over theirs, at its tip.
    pub weight: Kilograms,
}

impl State {
    /// Sets blade `index` apart from the others by `set`, or back among them with none.
    pub fn set_blade(&mut self, rotor: &Rotor, index: u32, set: BladeSet) {
        if self.sets.is_empty() {
            self.sets = (0..rotor.blade.count).map(|_| BladeSet::default()).collect();
        }
        if let Some(s) = usize::try_from(index).ok().and_then(|i| self.sets.get_mut(i)) {
            *s = set;
        }
    }

    /// The hub's pull from blades that do not weigh alike, turning at `spin`, rad/s: its mean over a step that starts at the azimuth and lasts
    /// the seconds `from` gives, hub axes, N.
    pub(super) fn weighed(&self, rotor: &Rotor, spin: f64, (from, dt): (f64, f64)) -> DVec3 {
        let turned = spin * dt;
        if self.sets.is_empty() || turned <= 0.0 {
            return DVec3::ZERO;
        }
        let spacing = TAU / f64::from(rotor.blade.count.max(1));
        let mut sum = DVec3::ZERO;
        let mut psi = from;
        for (index, set) in (0_u32..).zip(&self.sets) {
            // A weight goes with the tip that it is in.
            if self.left(index) >= 1.0 {
                let ((s0, c0), (s1, c1)) = (det::sin_cos(psi), det::sin_cos(psi + turned));
                let moment = set.weight.value() * rotor.blade.radius.value();
                sum += DVec3::new(s1 - s0, c0 - c1, 0.0) * (moment * spin * spin / turned);
            }
            psi += spacing;
        }
        sum
    }
}
