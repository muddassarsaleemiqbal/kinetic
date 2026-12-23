//! Suspension and steering (`docs/PLAN.md` §5.4, §22.3; `docs/decisions.md` §772): the force laws of what stands between a
//! wheel and a body and between a driver and the front wheels, with no bodies and no solver (`traction` group, rank 10), as
//! `kn-tyre` is the tyre's.
//!
//! - [`spring`]: coil springs, torsion bars and anti-roll bars from their wire and their lengths.
//! - [`leaf`]: a stack of leaves, whose friction on one another is most of a truck's damping.
//! - [`damper`]: a damper from its piston, its valves, its gas and its oil: how it cavitates, heats, fades and leaks.
//! - [`stop`]: a bump stop of foamed polyurethane.
//! - [`gas`]: a hydropneumatic strut on its accumulator.
//! - [`axlebox`]: a freight bogie's nested coils and the friction its load gives it.
//! - [`arm`]: a strut's lower arm, which a kerb folds.
//! - [`stay`]: a gas strut that holds a lid up.
//! - [`steel`]: how a spring sets, sags, tires and breaks.
//! - [`wound`]: a coil that is wound up, a door's.
//! - [`steer`]: a rack on its column, what helps it, and what the driver feels.
//! - [`hands`]: a keyboard's or a mouse's hands and feet (`tyres-tracks-rail.md` §5.2).
//!
//! Forces are laws of geometry, material and fluid: a part has the rate its wire gives it, never one typed in.

pub mod arm;
pub mod axlebox;
pub mod damper;
pub mod gas;
pub mod hands;
pub mod leaf;
pub mod rod;
pub mod spring;
pub mod stay;
pub mod steel;
pub mod steer;
pub mod stop;
pub mod wound;

/// What pushes two ends apart, about where they stand: a force, how much less of it each metre further apart, and how much
/// less for each metre a second they part at.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Push {
    /// The force now, N, positive pushing the ends apart.
    pub force: f64,
    /// Its stiffness, N/m, never negative.
    pub stiffness: f64,
    /// Its damping, N·s/m, never negative.
    pub damping: f64,
}

impl core::ops::Add for Push {
    type Output = Self;

    fn add(self, o: Self) -> Self {
        Self { force: self.force + o.force, stiffness: self.stiffness + o.stiffness, damping: self.damping + o.damping }
    }
}
