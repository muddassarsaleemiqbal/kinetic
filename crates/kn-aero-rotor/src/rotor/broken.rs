//! Blades broken short: what is left of each, and what it does to the hub (`air-water-aero.md` §7.2).
//!
//! A blade is a uniform rod from its hinge, `e` out from the shaft, to its tip, so its inertia `I` about the hinge gives its mass,
//! `3 I / (R − e)²`. Broken off at `l R` it keeps `((l R − e) / (R − e))³` of its inertia. A blade turning at `Ω` pulls the hub out along
//! itself by what each bit of it weighs times `Ω²` times how far out it is, `3 I / (R − e)³ · ½ ((l R)² − e²) · Ω²`; whole blades
//! evenly spaced cancel, so the pull is only added up once one is broken. It turns with the rotor: the hub shakes once a
//! revolution.

#[cfg(test)]
mod tests;

use kn_math::{DVec3, det};
use kn_units::{KilogramMetersSquared, Kilograms};

use super::{Hub, Rotor, State};

impl Rotor {
    /// One whole blade's mass: that of the uniform rod whose inertia about the hinge is the blade's.
    #[must_use]
    pub fn blade_mass(&self) -> Kilograms {
        Kilograms::new(3.0 * self.inertia.value() / (self.arm() * self.arm()))
    }

    /// The pull on the hub of a blade `left` long, over the radius, turning at `spin`, N.
    pub(super) fn pull(&self, left: f64, spin: f64) -> f64 {
        let (end, hinge, arm) = (left * self.blade.radius.value(), self.out(), self.arm());
        let square = det::max(end * end - hinge * hinge, 0.0);
        1.5 * self.inertia.value() / (arm * arm * arm) * square * spin * spin
    }

    /// The share of its inertia about its hinge that a blade `left` long, over the radius, has: 1 whole, none broken off inside the hinge.
    pub(super) fn share(&self, left: f64) -> f64 {
        let hinge = self.out() / det::max(self.blade.radius.value(), 1.0e-9);
        let x = det::max((left - hinge) / (1.0 - hinge), 0.0);
        x * x * x
    }
}

impl State {
    /// How much of blade `index` is left on the hub, over the radius: 1 whole, 0 gone.
    #[must_use]
    pub fn left(&self, index: u32) -> f64 {
        self.left.get(usize::try_from(index).unwrap_or(usize::MAX)).copied().unwrap_or(1.0)
    }

    /// Whether any blade is broken.
    #[must_use]
    pub const fn is_broken(&self) -> bool {
        !self.left.is_empty()
    }

    /// Breaks blade `index` off at `at` of the radius. Returns how much of the radius was left on it until now, or
    /// `None`, changing nothing, for a blade the rotor lacks or one already shorter.
    pub fn cut(&mut self, rotor: &Rotor, index: u32, at: f64) -> Option<f64> {
        let (before, at) = (self.left(index), det::clamp(at, 0.0, 1.0));
        if index >= rotor.blade.count || at >= before {
            return None;
        }
        if self.left.is_empty() {
            self.left = (0..rotor.blade.count).map(|_| 1.0).collect();
        }
        if let Some(left) = usize::try_from(index).ok().and_then(|i| self.left.get_mut(i)) {
            *left = at;
        }
        // The blow that breaks a blade knocks its ice off.
        if let Some(ice) = usize::try_from(index).ok().and_then(|i| self.ice.get_mut(i)) {
            *ice = Default::default();
        }
        Some(before)
    }

    /// Knocks blade `index` about its flap hinge by `blow`, N·m·s about `a = −e_T`: what flaps with it takes it up as its
    /// rate. Returns `false` for a blade that has no hinge, whose hub takes the blow.
    pub fn knock(&mut self, rotor: &Rotor, index: u32, blow: f64) -> bool {
        let (which, way, share) = match rotor.hub {
            Hub::Rigid => return false,
            Hub::Articulated => (usize::try_from(index).unwrap_or(usize::MAX), 1.0, rotor.share(self.left(index))),
            Hub::Teetering => (
                0,
                if index.is_multiple_of(2) { 1.0 } else { -1.0 },
                rotor.share(self.left(0)) + rotor.share(self.left(1)),
            ),
        };
        let Some(flap) = self.flaps.get_mut(which).filter(|_| share > 0.0) else { return false };
        flap.rate += way * blow / (rotor.inertia.value() * share);
        true
    }

    /// Every blade's inertia about its hinge as it is now, summed.
    #[must_use]
    pub fn inertia(&self, rotor: &Rotor) -> KilogramMetersSquared {
        if self.left.is_empty() {
            return KilogramMetersSquared::new(f64::from(rotor.blade.count) * rotor.inertia.value());
        }
        rotor.inertia * self.left.iter().map(|&l| rotor.share(l)).sum::<f64>()
    }

    /// The pull of every blade on the hub at `spin`, the first at azimuth `psi` and the rest `spacing` apart: nothing
    /// while they are whole.
    pub(super) fn imbalance(&self, rotor: &Rotor, spin: f64, psi: f64, spacing: f64) -> DVec3 {
        let mut pull = DVec3::ZERO;
        let mut at = psi;
        for &left in &self.left {
            pull += DVec3::new(det::cos(at), det::sin(at), 0.0) * rotor.pull(left, spin);
            at += spacing;
        }
        pull
    }
}
