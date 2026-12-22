//! A warped brake disc in its caliper (`damage-wear-wear-faults.md` §2.2, item 3): each turn its thick place pushes the
//! piston back into the brake's fluid and its thin one lets it out, so the pressure pulses up the line to the pedal, and
//! the pads' grip with it: the wheel's brake torque judders at its own speed. Nothing here says how much. The fluid's and
//! the line's own give does.

use kn_net_core::{Handle, Network, PortMotion};
use kn_net_fluid::Cylinder;
use kn_physics::{JointFriction, JointId, JointMotion, World};
use kn_units::{Meters, MetersPerSecond, NewtonMeters};
use kn_wear::Disc;

/// A disc on a wheel's hinge, gripped by a floating caliper of one piston.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DiscBrake {
    /// The disc.
    pub disc: Disc,
    /// The wheel's hinge.
    pub joint: JointId,
    /// The caliper's piston.
    caliper: Handle<Cylinder>,
    /// The radius its pads rub at, and the piston's travel on a true disc.
    radius: Meters,
    home: Meters,
}

impl DiscBrake {
    /// `disc` on the wheel of `joint` in the caliper whose piston is `caliper`, `home` out on a true disc, its pads
    /// rubbing at `radius`.
    #[must_use]
    pub const fn new(disc: Disc, joint: JointId, caliper: Handle<Cylinder>, (radius, home): (Meters, Meters)) -> Self {
        Self { disc, joint, caliper, radius, home }
    }

    /// Before the network's step: puts the piston where the disc's thickness under the pads has it.
    pub fn prepare(&self, net: &mut Network<f64>, world: &World) {
        let Some(JointMotion::Turning { angle, rate }) = world.joint_motion(self.joint) else { return };
        let half = 0.5 * self.disc.warp().value();
        let (sin, cos) = (libm::sin(angle.value()), libm::cos(angle.value()));
        net.set_motion(
            self.caliper,
            PortMotion::Sliding {
                travel: Meters::new(self.home.value() - half * cos),
                rate: MetersPerSecond::new(half * sin * rate.value()),
            },
        );
    }

    /// After it: both pads' grip on the wheel at a friction coefficient `friction`.
    pub fn grip(&self, net: &Network<f64>, world: &mut World, friction: f64) -> NewtonMeters {
        let clamp = net.get(self.caliper).map_or(0.0, |c| c.force().value()).max(0.0);
        let torque = NewtonMeters::new(2.0 * friction * clamp * self.radius.value());
        world.set_joint_friction(self.joint, JointFriction { torque, ..JointFriction::default() });
        torque
    }
}
