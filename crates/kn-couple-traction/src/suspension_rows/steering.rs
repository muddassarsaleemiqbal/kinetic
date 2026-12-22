//! A rack and its column in the world: the rack a body that slides on the vehicle's, the column one that turns in it, between
//! them the torsion bar's row, and on the rack its helper's.
//!
//! The driver's hands are a row too: a row's force and a joint's drive are not solved together, and a light column between the
//! two stood 5 % off what it was turned with.
//!
//! A helper goes by the bar's twist. Its row stands on the rack alone and gives way as the rack follows the twist up, by how
//! much a radian of twist adds: explicit, a helper that gives 9 kN
//! for a few degrees shook its rack at every step.

use kn_math::DVec3;
use kn_physics::{ExternalKind, ExternalRowId, JointError, JointFriction, JointId, JointMotion, RowSide, World};
use kn_suspension::hands::Grip;
use kn_suspension::steer::{Help, Helper, Rack};
use kn_units::{CubicMetersPerSecond, MetersPerSecond, NewtonMeters, Newtons, Radians, RadiansPerSecond};

use super::{IDLE, about};

/// The share of critical the torsion bar's row damps the column's turning on it by: its valve's or its motor's, an estimate.
const DAMPED: f64 = 0.1;

/// How far ahead a helper leads the bar's twist, s: a motor's program answers how fast its sensor turns as well as how far, and
/// a pump's oil squeezes through restrictors set for the same. Without it either rings its rack on the bar: an estimate, two
/// of the world's steps at 240 Hz.
const LEADS: f64 = 1.0 / 120.0;

/// What a steering's helper has to work with.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Supply {
    /// Its pump's flow.
    pub flow: CubicMetersPerSecond,
    /// Whether its motor has current.
    pub live: bool,
}

/// What a steering is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Felt {
    /// The wheel's angle, rad, and the rack's place, m.
    pub angle: f64,
    /// The rack's place, m.
    pub rack: f64,
    /// The torsion bar's torque: what the driver feels, N·m.
    pub torque: f64,
    /// The helper's push on the rack, N, and the power it takes, W.
    pub help: f64,
    /// The power it takes, W.
    pub power: f64,
}

/// A steering.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Steering {
    /// The rack's slide and the column's hinge: the rack goes the way its slide counts as the column turns the way its hinge
    /// does.
    pub slide: JointId,
    /// The column's hinge.
    pub column: JointId,
    /// The rack.
    pub rack: Rack,
    /// What helps it.
    pub helper: Helper,
    bar: ExternalRowId,
    help: ExternalRowId,
    hands: ExternalRowId,
    /// What it did as it was last set.
    pub felt: Felt,
}

impl Steering {
    /// `rack` on its `slide` and `column`, with `helper`.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`].
    pub fn new(
        world: &mut World,
        [slide, column]: [JointId; 2],
        (rack, helper): (Rack, Helper),
    ) -> Result<Self, JointError> {
        let on = |joint, j: f64| RowSide::Joint { joint, j: DVec3::X * j };
        let bar = world.add_external_row(&[on(column, 1.0), on(slide, -1.0 / rack.reach())], IDLE)?;
        let help = world.add_external_row(&[on(slide, 1.0)], IDLE)?;
        let hands = world.add_external_row(&[on(column, 1.0)], IDLE)?;
        let none = JointFriction::default();
        world.set_joint_friction(slide, JointFriction { force: rack.friction, ..none });
        world.set_joint_friction(column, JointFriction { torque: rack.drag, ..none });
        Ok(Self { slide, column, rack, helper, bar, help, hands, felt: Felt::default() })
    }

    /// The wheel's angle and rate, and the rack's place and rate.
    fn motion(&self, world: &World) -> Option<[f64; 4]> {
        let Some(JointMotion::Turning { angle, rate }) = world.joint_motion(self.column) else { return None };
        let Some(JointMotion::Sliding { travel, rate: along }) = world.joint_motion(self.slide) else { return None };
        Some([angle.value(), rate.value(), travel.value(), along.value()])
    }

    /// The wheel's angle and how fast it turns; none where a joint is gone.
    #[must_use]
    pub fn wheel(&self, world: &World) -> Option<(Radians, RadiansPerSecond)> {
        self.motion(world).map(|[angle, rate, ..]| (Radians::new(angle), RadiansPerSecond::new(rate)))
    }

    /// Sets it for a coming step, `hands` on its wheel, with `supply` for its helper and the vehicle going at `speed`. False
    /// where a joint is gone or the world refused it.
    pub fn prepare(&mut self, world: &mut World, hands: Grip, supply: Supply, speed: MetersPerSecond) -> bool {
        let Some([angle, turning, place, along]) = self.motion(world) else { return false };
        let reach = self.rack.reach();
        let twist = Radians::new(angle - place / reach);
        let (torque, stiffness) = self.rack.torque(twist);
        let damping = 2.0 * DAMPED * libm::sqrt(stiffness.value() * self.rack.inertia.value());
        let twisting = turning - along / reach;
        let bar = about(-torque.value() - damping * twisting, (stiffness.value(), damping), twisting);
        let rate = MetersPerSecond::new(along);
        let helped = match self.helper {
            Helper::None => Help::default(),
            Helper::Hydraulic(oil) => oil.help(supply.flow, twist, rate),
            Helper::Electric(motor) => motor.help((torque, stiffness), speed, rate, supply.live),
        };
        // It gives no more than it has, and comes off that as soon as the twist asks less.
        let stiffness = helped.rises / reach;
        let leads = LEADS * stiffness;
        // The wheel turns on within the step, and the rack follows it: held to where the wheel was, a rack that keeps up at 4
        // mm/s lost 760 N of 4.6 kN.
        let on = stiffness * world.settings().step.value() * turning * reach;
        let asked = helped.asked + on + leads * (turning * reach - along);
        let help = match about(asked, (stiffness, helped.damping + leads), along) {
            ExternalKind::Compliant { stiffness, damping, position, .. } => {
                ExternalKind::Compliant { stiffness, damping, position, least: -helped.most, most: helped.most }
            }
            other => other,
        };
        self.felt = Felt { angle, rack: place, torque: torque.value(), help: helped.force, power: helped.power };
        let hold = about(hands.torque.value(), (hands.stiffness.value(), hands.damping.value()), turning);
        world.set_external_row(self.bar, bar)
            && world.set_external_row(self.help, help)
            && world.set_external_row(self.hands, hold)
    }

    /// Wears or oils its rack: its friction now.
    pub fn drags(&mut self, world: &mut World, friction: Newtons) -> bool {
        self.rack.friction = friction;
        world.set_joint_friction(self.slide, JointFriction { force: friction, torque: NewtonMeters::new(0.0) })
    }
}
