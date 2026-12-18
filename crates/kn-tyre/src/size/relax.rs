//! A generated tyre's carcass stiffness (`tyres.md` §2.4): the spring `k_c = C / σ` along and across, from the slip and
//! cornering stiffnesses at the nominal load and placard pressure over the class's relaxation lengths at small slip.
//!
//! The design gives the relaxation lengths as ranges per class, `σ_κ` 0.10–0.25 m and `σ_α` 0.30–0.55 m for a
//! passenger tyre, 0.25–0.45 m and 0.55–0.90 m for a truck or agricultural one (`tyres.md` §2.4, after Pacejka, *Tire
//! and Vehicle Dynamics*, 3rd ed., 2012, §7.2.2 and Fig. 7.12); each class takes its range's middle (`docs/decisions.md`
//! §283). The carcass carries no damper: the relaxation's equation is the spring in series with the tread's damper
//! `C_sec / V_r` alone (`tyres.md` §2.4; Pacejka 2012, eq. 7.11), so none is added that no source gives.

use kn_units::Newtons;

use super::{Class, Generated};
use crate::relax::CarcassStiffness;

/// The relaxation lengths `(σ_κ, σ_α)` at small slip, metres: each range's middle.
const fn lengths(class: Class) -> [f64; 2] {
    match class {
        Class::Passenger | Class::LightTruck => [0.175, 0.425],
        Class::Truck | Class::Agricultural | Class::EarthMover | Class::Aircraft => [0.35, 0.725],
    }
}

impl Generated {
    /// The carcass's spring along and across, `C(F_z0, p₀) / σ` (`tyres.md` §2.4), with no damper and no twist.
    #[must_use]
    pub fn carcass(&self) -> CarcassStiffness {
        let (load, pressure) = (self.load.nominal_load, self.load.nominal_pressure);
        let c = [self.load.slip_stiffness(load, pressure), self.load.cornering_stiffness(load, pressure)];
        let spring = core::array::from_fn(|i| {
            let (c, sigma) = (c.get(i).map_or(0.0, |c: &Newtons| c.value()), lengths(self.class).get(i).copied());
            sigma.map_or(0.0, |s| c / s)
        });
        CarcassStiffness { spring, damper: [0.0; 2], torsion: 0.0, torsion_damper: 0.0 }
    }
}
