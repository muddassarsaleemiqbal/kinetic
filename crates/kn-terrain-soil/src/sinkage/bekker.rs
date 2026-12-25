//! Bekker's pressure–sinkage law (Bekker, *Theory of Land Locomotion*, 1956; *Introduction to Terrain-Vehicle
//! Systems*, 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4):
//!
//! ```text
//! p(z) = (k_c / b + k_φ) · zⁿ
//! ```
//!
//! with `b` the smaller side of the plate. Reece's non-dimensional form (Reece, "Principles of soil–vehicle
//! mechanics", *Proc. IMechE Automobile Division* 180(9), 1965) makes the frictional term grow as `b^(1−n)`, which
//! Bekker's leaves out; below [`REFERENCE_WIDTH`] the frictional modulus is scaled by it (`terrain.md` §3.1), so a
//! narrow foot or grouser does not take Bekker's well-known error on narrow plates in sand.

use kn_units::{Meters, Pascals};

/// The plate width at which Bekker's and Reece's forms are matched: 0.25 m (`terrain.md` §3.1).
pub const REFERENCE_WIDTH: Meters = Meters::new(0.25);

/// A soil's pressure–sinkage law. The moduli are SI numbers of fractional dimension: `k_c` in N/m^(n+1), `k_phi` in
/// N/m^(n+2) (Wong's tables give kN).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bekker {
    /// The sinkage exponent `n`.
    pub n: f64,
    /// The cohesive modulus `k_c`, N/m^(n+1).
    pub k_c: f64,
    /// The frictional modulus `k_φ`, N/m^(n+2).
    pub k_phi: f64,
}

impl Bekker {
    /// The law for a plate of width `width`: Reece's width correction `k_φ · (b / b_ref)^(1−n)` below
    /// [`REFERENCE_WIDTH`], unchanged at or above it.
    #[must_use]
    pub fn narrow(&self, width: Meters) -> Self {
        let b = width.value();
        let r = REFERENCE_WIDTH.value();
        if !(b > 0.0 && b < r) {
            return *self;
        }
        Self { k_phi: self.k_phi * libm::pow(b / r, 1.0 - self.n), ..*self }
    }

    /// The modulus `k_c / b + k_φ` for a plate of width `width` (N/m^(n+2)), Reece's width correction included.
    #[must_use]
    pub fn modulus(&self, width: Meters) -> f64 {
        let law = self.narrow(width);
        let b = width.value();
        if b > 0.0 { law.k_c / b + law.k_phi } else { 0.0 }
    }

    /// The virgin pressure at sinkage `z` under a plate of width `width`: zero at or above the surface.
    #[must_use]
    pub fn pressure(&self, width: Meters, z: Meters) -> Pascals {
        if z.value() > 0.0 { self.stiff(self.modulus(width)).pressure(z) } else { Pascals::new(0.0) }
    }

    /// The law for a plate whose modulus ([`Bekker::modulus`]) is known to be `modulus`, to ask several things of.
    #[must_use]
    pub const fn stiff(&self, modulus: f64) -> Plate {
        Plate { modulus, n: self.n }
    }

    /// The sinkage at which the virgin curve reaches `pressure` under a plate of width `width`: the inverse of
    /// [`Bekker::pressure`]. Zero for no pressure, or a soil that carries nothing.
    #[must_use]
    pub fn sinkage(&self, width: Meters, pressure: Pascals) -> Meters {
        self.stiff(self.modulus(width)).sinkage(pressure)
    }
}

/// Bekker's law under one plate, its modulus worked out ([`Bekker::stiff`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plate {
    modulus: f64,
    n: f64,
}

impl Plate {
    /// [`Bekker::pressure`].
    #[must_use]
    pub fn pressure(&self, z: Meters) -> Pascals {
        let z = z.value();
        if z > 0.0 { Pascals::new(self.modulus * libm::pow(z, self.n)) } else { Pascals::new(0.0) }
    }

    /// [`Bekker::sinkage`].
    #[must_use]
    pub fn sinkage(&self, pressure: Pascals) -> Meters {
        let (p, k) = (pressure.value(), self.modulus);
        if p > 0.0 && k > 0.0 && self.n > 0.0 { Meters::new(libm::pow(p / k, 1.0 / self.n)) } else { Meters::new(0.0) }
    }
}
