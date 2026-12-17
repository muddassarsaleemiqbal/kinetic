//! Unloading and reloading (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4, eqs. 2.13–2.14): soil is
//! elasto-plastic. Pressed to `z_u` and let go, it springs back along a stiff straight line
//!
//! ```text
//! p = p_u − k_u · (z_u − z),   k_u = k_0 + A_u · z_u,   p_u = p_virgin(z_u)
//! ```
//!
//! to the plastic rut `z_p = z_u − p_u / k_u`, and reloading climbs the same line until it meets the virgin curve at
//! `z_u` and yields along it again. The deepest sinkage `z_u` is the cell's memory: a parked vehicle does not creep,
//! and a second wheel in the rut sinks little (`terrain.md` §3.1, §3.3).

use kn_units::{Meters, Pascals, PascalsPerMeter};

use crate::Bekker;

/// A soil's unloading–reloading stiffness: `k_u = k_0 + A_u · z_u`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reload {
    /// The stiffness `k_0` of the line at no sinkage.
    pub k_0: PascalsPerMeter,
    /// How fast the line stiffens with the deepest sinkage, `A_u`, in N/m⁴.
    pub a_u: f64,
}

impl Reload {
    /// The line's slope `k_u` once soil has been pressed to `deepest`.
    #[must_use]
    pub fn slope(&self, deepest: Meters) -> PascalsPerMeter {
        PascalsPerMeter::new(self.k_0.value() + self.a_u * deepest.value().max(0.0))
    }
}

/// A patch of ground's memory of its deepest sinkage, `z_u`, measured from the undisturbed surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rut {
    /// The deepest sinkage it has been pressed to.
    pub deepest: Meters,
}

impl Rut {
    /// Undisturbed ground.
    #[must_use]
    pub const fn new() -> Self {
        Self { deepest: Meters::new(0.0) }
    }

    /// The pressure at sinkage `z` under a plate of width `width`: the virgin curve below the deepest sinkage, the
    /// reloading line above it, never pulling (`p ≥ 0`).
    #[must_use]
    pub fn pressure(&self, law: &Bekker, reload: &Reload, width: Meters, z: Meters) -> Pascals {
        let zu = self.deepest.value();
        if z.value() >= zu {
            return law.pressure(width, z);
        }
        let pu = law.pressure(width, self.deepest).value();
        let ku = reload.slope(self.deepest).value();
        Pascals::new((pu - ku * (zu - z.value())).max(0.0))
    }

    /// The plastic rut left when the load is taken off: `z_p = max(0, z_u − p_u / k_u)`.
    #[must_use]
    pub fn plastic(&self, law: &Bekker, reload: &Reload, width: Meters) -> Meters {
        let zu = self.deepest.value();
        let ku = reload.slope(self.deepest).value();
        if zu <= 0.0 || ku <= 0.0 {
            return Meters::new(0.0);
        }
        let pu = law.pressure(width, self.deepest).value();
        Meters::new((zu - pu / ku).max(0.0))
    }

    /// Records a sinkage reached: the memory deepens only where `z` passes it (plastic yield onto the virgin curve).
    pub fn press(&mut self, z: Meters) {
        if z.value() > self.deepest.value() {
            self.deepest = z;
        }
    }
}
