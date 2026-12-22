//! A hinge's rolling bearing worn out (`damage-wear-wear-faults.md` §2.4): the load the world puts on the hinge and the
//! way it turns spend its [`Bearing`]'s life by ISO 281, and what that life is worth is the hinge's own dry friction
//! ([`World::set_joint_friction`]).
//!
//! Sound, it drags by `½ μ P d` (SKF, *Rolling bearings*, PUB BU/P1 17000, "Estimating the frictional moment": μ =
//! 0.0015 for a deep-groove ball bearing). Its raceways spalling, from 80 % of its life on, that grows from half as
//! much again to three times; and at the end it seizes: its rings are one, and the hinge turns only where what drives
//! it slips a ring on its seat.

use kn_physics::{JointFriction, JointId, JointMotion, World};
use kn_units::{Meters, NewtonMeters, Newtons, Watts};
use kn_wear::{Bearing, BearingStage};

/// The coefficient of friction of a deep-groove ball bearing, on its bore's radius.
const ROLLING: f64 = 0.0015;
/// How many times that a bearing drags with its first spall, and with its last.
const SPALLED: [f64; 2] = [1.5, 3.0];
/// The share of its life its raceways start to spall at.
const SPALLING: f64 = 0.8;
/// ISO 281's equivalent load for a deep-groove ball bearing at a middling axial load (`f₀ F_a / C₀` = 1.03, Table 3):
/// the radial load alone up to `F_a / F_r` = 0.28, and `0.56 F_r + 1.55 F_a` past it.
const AXIAL: [f64; 3] = [0.28, 0.56, 1.55];
/// The change in its friction, as a share, that its joint is told of.
const TOLD: f64 = 0.02;

/// A hinge's rolling bearing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WornBearing {
    /// The hinge it is.
    pub joint: JointId,
    /// The bearing and what is left of it.
    pub bearing: Bearing,
    /// Its bore.
    pub bore: Meters,
    /// The torque a ring turns on its seat at: what a seized one still passes.
    pub seat: NewtonMeters,
    /// Its lubricant's viscosity over the least it needs, κ: 1 or more in good order, 0.1 dry.
    pub viscosity: f64,
    /// ISO 281's contamination factor, `e_c`: 0.6 for filtered oil, 0.05 for a torn seal.
    pub cleanness: f64,
    /// The friction its joint has been given, N·m.
    told: f64,
}

/// ISO 281's equivalent load on it for a radial and an axial load.
fn equivalent(radial: f64, axial: f64) -> f64 {
    let [limit, x, y] = AXIAL;
    if axial > limit * radial { radial.max(x * radial + y * axial) } else { radial }
}

impl WornBearing {
    /// The bearing of the hinge `joint`: new or part worn, its bore, and the torque its seat holds; well oiled and clean.
    #[must_use]
    pub const fn new(joint: JointId, bearing: Bearing, bore: Meters, seat: NewtonMeters) -> Self {
        Self { joint, bearing, bore, seat, viscosity: 1.0, cleanness: 0.6, told: 0.0 }
    }

    /// Its drag under an equivalent load of `load`, N·m.
    fn drag(&self, load: f64) -> f64 {
        let rolling = 0.5 * ROLLING * load * self.bore.value();
        match self.bearing.stage() {
            BearingStage::Sound => rolling,
            BearingStage::Spalling => {
                let [first, last] = SPALLED;
                let along = (self.bearing.consumed() - SPALLING) / (1.0 - SPALLING);
                rolling * (first + (last - first) * along)
            }
            BearingStage::Seized => self.seat.value().max(rolling),
        }
    }

    /// Spends the life of the step `world` has just taken, and gives the hinge the friction it has now; returns the heat
    /// it made. A hinge that has broken wears no more.
    pub fn step(&mut self, world: &mut World) -> Watts {
        let (Some(JointMotion::Turning { rate, .. }), Some(load)) =
            (world.joint_motion(self.joint), world.joint_load(self.joint))
        else {
            return Watts::new(0.0);
        };
        // The joint's x axis is the shaft's.
        let load = equivalent(libm::hypot(load.force.y, load.force.z), load.force.x.abs());
        let turned = rate.value().abs() * world.settings().step.value() / core::f64::consts::TAU;
        if turned > 0.0 {
            self.bearing.turn(turned, Newtons::new(load), self.viscosity, self.cleanness);
        }
        let drag = self.drag(load);
        if (drag - self.told).abs() > TOLD * self.told {
            let friction = JointFriction { torque: NewtonMeters::new(drag), force: Newtons::new(0.0) };
            if world.set_joint_friction(self.joint, friction) {
                self.told = drag;
            }
        }
        Watts::new(self.told * rate.value().abs())
    }

    /// Fits a new one in its place, and frees the hinge.
    pub fn renew(&mut self, world: &mut World) {
        self.bearing = Bearing::ball(self.bearing.dynamic, self.bearing.fatigue_limit);
        self.told = 0.0;
        let _ = world.set_joint_friction(self.joint, JointFriction::default());
    }
}
