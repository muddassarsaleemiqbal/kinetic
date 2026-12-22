//! The intake's mouth and the water in the intake path.
//!
//! The mouth is a round sharp-edged opening facing the air, so it takes the orifice and weir laws of
//! [`crate::opening`] with the engine side's surface far below (the water falls free into the duct). The manifold's
//! vacuum adds `Δp/(ρ g)` to the orifice's head only once the mouth is wholly under water: while any of it is above,
//! the engine draws its air through that part and the vacuum at the mouth is small. The orifice law under water is
//! Torricelli's; the weir is Henderson's (*Open Channel Flow*, 1966); the discharge coefficient is Ruponen's for
//! sharp openings (2007), as in [`crate::opening`].

use kn_math::{DQuat, DVec3, det};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, Pascals, Seconds,
};

use crate::opening::{Opening, Regime, Room};

/// An engine's air intake: where its mouth is on the machine and how wide it is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Intake {
    mouth: Opening,
}

impl Intake {
    /// A round mouth of `diameter` centred at `centre`, the machine's body axes.
    #[must_use]
    pub fn round(centre: DVec3, diameter: Meters) -> Self {
        Self { mouth: Opening::round(centre, diameter, [Room::Sea, Room::Sea]) }
    }

    /// The mouth.
    #[must_use]
    pub fn mouth(&self) -> &Opening {
        &self.mouth
    }

    /// The water the mouth takes in at the pose `(position, rotation)` under a surface at `surface`, with the
    /// manifold `vacuum` below the air outside, in water of `density` under `gravity`.
    #[must_use]
    pub fn inflow(
        &self,
        pose: (DVec3, DQuat),
        surface: Meters,
        vacuum: Pascals,
        (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
    ) -> CubicMetersPerSecond {
        let placed = self.mouth.place(pose);
        let g = gravity.value();
        let q = match placed.regime(surface.value(), f64::NEG_INFINITY, g) {
            Regime::Dry => 0.0,
            Regime::Weir { over, coefficient, .. } => coefficient * over * det::sqrt(over),
            Regime::Orifice { head, coefficient, .. } => {
                let suction = vacuum.value().max(0.0) / (density.value() * g);
                coefficient * det::sqrt(head + suction)
            }
        };
        CubicMetersPerSecond::new(q)
    }

    /// The share of the mouth above a surface at `surface`, by height: 1 dry, 0 under, so the air path can be
    /// narrowed as the water rises over it.
    #[must_use]
    pub fn breathing(&self, pose: (DVec3, DQuat), surface: Meters) -> f64 {
        let placed = self.mouth.place(pose);
        let span = placed.top - placed.sill;
        if span <= 0.0 {
            return if surface.value() < placed.centre { 1.0 } else { 0.0 };
        }
        det::clamp((placed.top - surface.value()) / span, 0.0, 1.0)
    }
}

/// The water in an engine's intake path: what its duct and airbox hold before any reaches the ports, and what has
/// gathered past them for the next intake stroke.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Induction {
    trap: CubicMeters,
    held: CubicMeters,
    waiting: CubicMeters,
}

impl Induction {
    /// An intake path whose duct and airbox hold `trap` of water first.
    #[must_use]
    pub fn new(trap: CubicMeters) -> Self {
        Self { trap, held: CubicMeters::new(0.0), waiting: CubicMeters::new(0.0) }
    }

    /// The water the duct and airbox now hold.
    #[must_use]
    pub fn held(&self) -> CubicMeters {
        self.held
    }

    /// The water past them, waiting for the next intake stroke.
    #[must_use]
    pub fn waiting(&self) -> CubicMeters {
        self.waiting
    }

    /// Takes in `inflow` for `dt`: the trap fills first, the rest waits at the ports.
    pub fn fill(&mut self, inflow: CubicMetersPerSecond, dt: Seconds) {
        let water = inflow.value().max(0.0) * dt.value();
        let room = (self.trap.value() - self.held.value()).max(0.0);
        let kept = water.min(room);
        self.held = CubicMeters::new(self.held.value() + kept);
        self.waiting = CubicMeters::new(self.waiting.value() + water - kept);
    }

    /// One cylinder's intake stroke: it draws in all the water waiting at the ports.
    pub fn draw(&mut self) -> CubicMeters {
        core::mem::replace(&mut self.waiting, CubicMeters::new(0.0))
    }
}
