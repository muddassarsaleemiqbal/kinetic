//! A converter's lock-up clutch (`machines-drivetrain.md` §3.1): a wet clutch from the pump to the turbine, beside the
//! fluid, which takes the converter's slip away once the turbine has nearly caught the pump.
//!
//! Its valve shuts it when the turbine turns fast enough to carry the engine and has reached the coupling point, past
//! which the fluid multiplies no torque and only loses speed (Naunheimer, *Automotive Transmissions*, 2nd ed. 2011,
//! ch. 4). It opens when the turbine falls too slow for the engine, so that the fluid takes the engine through a stall,
//! and while the box behind it shifts. The pressure comes up over the valve's own time and leaves at once, and is never
//! more than the transmission's supply: a supply that has failed leaves the clutch slipping.

use kn_units::{Pascals, RadiansPerSecond, Seconds};

use crate::clutch::{WetClutch, WetSpec};
use crate::line::{Driveline, Motion, Part, Plan, Shaft, Solved};

/// A lock-up clutch's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LockUpSpec {
    /// The clutch.
    pub clutch: WetSpec,
    /// The turbine's share of the pump's speed it shuts at: the converter's coupling point.
    pub ratio: f64,
    /// The turbine's least speed to shut at.
    pub shuts: RadiansPerSecond,
    /// The turbine's speed it opens below.
    pub opens: RadiansPerSecond,
    /// The pressure it is shut with.
    pub pressure: Pascals,
    /// How long that pressure takes to come up.
    pub fill: Seconds,
}

/// A lock-up clutch and its valve.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LockUp {
    spec: LockUpSpec,
    clutch: WetClutch,
    pump: Shaft,
    turbine: Shaft,
    supply: f64,
    allowed: bool,
    shut: bool,
    applied: f64,
}

impl LockUp {
    /// A lock-up clutch from `pump` to `turbine`, open, its supply whole.
    pub fn new(line: &mut Driveline, pump: Shaft, turbine: Shaft, spec: LockUpSpec) -> Self {
        let clutch = WetClutch::new(line, pump, Some(turbine), spec.clutch);
        let supply = spec.pressure.value();
        Self { spec, clutch, pump, turbine, supply, allowed: true, shut: false, applied: 0.0 }
    }

    /// Lets its valve shut it, or holds it open (a driver's switch, a box that is shifting).
    pub const fn allow(&mut self, allowed: bool) {
        self.allowed = allowed;
    }

    /// The transmission's supply pressure: the most its valve can give it.
    pub fn set_supply(&mut self, pressure: Pascals) {
        self.supply = pressure.value().max(0.0);
    }

    /// Whether its valve is shutting it.
    #[must_use]
    pub const fn shut(&self) -> bool {
        self.shut
    }

    /// Whether its plates hold without slip.
    #[must_use]
    pub const fn holding(&self) -> bool {
        self.shut && self.clutch.plates().sticking()
    }

    /// Its clutch.
    #[must_use]
    pub const fn clutch(&self) -> &WetClutch {
        &self.clutch
    }
}

impl Part for LockUp {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let (p, t) = (motion.rate(self.pump), motion.rate(self.turbine));
        self.shut = self.allowed
            && if self.shut {
                t > self.spec.opens.value()
            } else {
                t > self.spec.shuts.value() && t >= self.spec.ratio * p
            };
        let full = self.spec.pressure.value().min(self.supply);
        let rise = self.spec.pressure.value() * motion.step() / self.spec.fill.value().max(motion.step());
        self.applied = if self.shut { (self.applied + rise).min(full) } else { 0.0 };
        self.clutch.set_pressure(Pascals::new(self.applied));
        self.clutch.prepare(motion, plan);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.clutch.settle(motion, solved);
    }

    fn heat(&self) -> f64 {
        self.clutch.heat_made().value()
    }
}
