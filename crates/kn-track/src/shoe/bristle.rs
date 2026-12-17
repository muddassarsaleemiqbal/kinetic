//! A shoe's shear state: Janosi and Hanamoto's law as a Dahl bristle, stepped exactly (`tracks.md` §4.2).
//!
//! Dahl's model (Dahl 1968; Canudas de Wit et al. 1995) carries the shear displacement `z` of the soil under a shoe as
//! a bristle: `dz/dt = a − |a| z / K`, with `a = w u` the shoe's slip velocity over the ground `u` weighted by its
//! contact fraction `w`. Sheared one way from rest it grows as `z = K (1 − e^(−j/K))` with `j = ∫ |a| dt`, so the force
//! `τ_max A z / K` is Janosi and Hanamoto's law exactly (Janosi & Hanamoto 1961; Wong, *Theory of Ground Vehicles*,
//! 4th ed., 2008, eq. 2.28). On a reversal the bristle unloads through zero at once, dissipating, never storing.
//!
//! **The exact step.** With `a` held over a step `h` the equation is linear: `z(h) = z₀ e^(−x) + a h φ(x)`,
//! `x = |a| h / K`, `φ(x) = (1 − e^(−x)) / x`. One step at any `h` is exact for a constant slip, so the bristle needs
//! no substeps of its own.
//!
//! **A brittle soil** (Wong & Preston-Thomas 1983; Wong 2008 §2.5) rises to its peak at `j = K_w` and softens to
//! `K_r τ_max`. Its law is `τ_max (1 − e^(−j/K_w)) η(j)` with the hump
//! `η(j) = K_r [1 + (1 / (K_r (1 − e⁻¹)) − 1) e^(1 − j/K_w)]`, so the bristle's force is `τ_max (z / K_w) η(j)` with
//! `j` the shoe's total sheared travel since it touched down. A residual ratio of one is ductile (η = 1), as in
//! `kn_terrain_soil::brittle`.

use kn_units::{Meters, MetersPerSecond, Seconds};

/// `φ(x) = (1 − e^(−x)) / x`, by its series below `1e-4` where the quotient loses digits.
#[must_use]
pub fn phi(x: f64) -> f64 {
    if x.abs() < 1e-4 { 1.0 - x / 2.0 + x * x / 6.0 } else { -libm::expm1(-x) / x }
}

/// Wong and Preston-Thomas's hump `η(j)` for a soil whose residual to peak ratio is `residual` and whose peak is at
/// `peak`; one for a ductile soil (`residual ≥ 1`) or a peak at no displacement.
#[must_use]
pub fn hump(travel: Meters, peak: Meters, residual: f64) -> f64 {
    let kw = peak.value();
    if residual >= 1.0 || kw.is_nan() || kw <= 0.0 || residual.is_nan() || residual <= 0.0 {
        return 1.0;
    }
    let lift = 1.0 / (residual * (1.0 - libm::exp(-1.0))) - 1.0;
    residual * (1.0 + lift * libm::exp(1.0 - travel.value().max(0.0) / kw))
}

/// A shoe's shear bristle over the ground plane (along and across the track) and its sheared travel.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bristle {
    /// The shear displacement `z`, along and across.
    pub z: [Meters; 2],
    /// The total sheared travel `j = ∫ |w u| dt` since the shoe touched down.
    pub travel: Meters,
}

impl Bristle {
    /// One exact step `h` at slip velocity `slip` and contact fraction `weight`, against the soil's modulus `modulus`.
    pub fn step(&mut self, slip: [MetersPerSecond; 2], weight: f64, h: Seconds, modulus: Meters) {
        let w = weight.clamp(0.0, 1.0);
        let a = [w * slip[0].value(), w * slip[1].value()];
        let speed = libm::hypot(a[0], a[1]);
        let k = modulus.value();
        let dt = h.value().max(0.0);
        if k.is_nan() || k <= 0.0 {
            self.z = [Meters::new(0.0); 2];
        } else {
            let x = speed * dt / k;
            let (decay, gain) = (libm::exp(-x), dt * phi(x));
            let [z0, z1] = self.z;
            self.z = [Meters::new(z0.value() * decay + a[0] * gain), Meters::new(z1.value() * decay + a[1] * gain)];
        }
        self.travel += Meters::new(speed * dt);
    }

    /// The bristle's share of the shoe's strength along and across, `(z / K) η(j)`, each in `[−η, η]`.
    #[must_use]
    pub fn share(&self, modulus: Meters, residual: f64) -> [f64; 2] {
        let k = modulus.value();
        if k.is_nan() || k <= 0.0 {
            return [0.0; 2];
        }
        let eta = hump(self.travel, modulus, residual);
        self.z.map(|z| z.value() / k * eta)
    }
}
