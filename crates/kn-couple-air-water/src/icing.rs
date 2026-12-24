//! Ice on what flies (`docs/design/air-water-aero.md` §2.6): the supercooled water `kn-atmo` finds in the air, grown on
//! a body's wings and a rotor's blades, its weight on the body and the pieces the blades throw into the world.
//!
//! [`icing`] reads the conditions off an air sample. [`AeroBody::ice`] and [`RotorMount::ice`] are called once a second
//! or so in them (§2.6's rate) and in warm or dry air too, where what there is melts or stays; [`AeroBody::load`] and
//! [`RotorMount::load`] then fly the iced sections every step and carry the ice's weight.

use kn_aero_surface::{Icing, LeadingEdge};
use kn_atmo::AtmoSample;
use kn_math::DVec3;
use kn_physics::{Burden, World};
use kn_units::{Kilograms, MetersPerSecond, Seconds};

use crate::{AeroBody, Medium, RotorMount};

/// The icing conditions in the air `sample` found.
#[must_use]
pub const fn icing(sample: &AtmoSample) -> Icing {
    Icing {
        water: sample.water,
        droplet: sample.droplet,
        temperature: sample.temperature,
        viscosity: sample.dynamic_viscosity,
        density: sample.density,
    }
}

/// Ice a rotor has thrown off, as it leaves the blade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thrown {
    /// Its mass.
    pub mass: Kilograms,
    /// Where it leaves, world axes.
    pub at: DVec3,
    /// Its velocity there, world axes, m/s.
    pub velocity: DVec3,
}

impl AeroBody {
    /// Grows or melts the ice on every wing's leading edge over `dt` in `icing`, at the body's own airspeed in
    /// `medium`, with its heaters or boots taking `deice` off it. Returns `false`, doing nothing, for a body the world
    /// does not move.
    pub fn ice(&mut self, world: &World, medium: &Medium, icing: &Icing, deice: MetersPerSecond, dt: Seconds) -> bool {
        let Some((v, _)) = world.velocity(self.body) else { return false };
        let speed = (medium.wind - v).length();
        let mach = speed / medium.sound.value().max(1.0);
        for mounted in &mut self.wings {
            for i in 0..mounted.wing.strips().len() {
                let Some(edge) = mounted.wing.strips().get(i).map(|s| LeadingEdge::of(s.section.thickness, s.chord))
                else {
                    continue;
                };
                if let Some(ice) = mounted.wing.ice_mut(i) {
                    ice.grow(icing, edge, MetersPerSecond::new(speed), mach, deice, dt);
                }
            }
        }
        true
    }

    /// The ice on its wings, and its middle in the body's axes.
    #[must_use]
    pub fn iced(&self) -> (Kilograms, DVec3) {
        let (mut mass, mut moment) = (0.0, DVec3::ZERO);
        for m in &self.wings {
            for s in m.wing.strips() {
                let on = s.ice.mass * (s.end - s.start).length();
                mass += on;
                moment += (m.origin + m.turn * ((s.start + s.end) * 0.5)) * on;
            }
        }
        (Kilograms::new(mass), if mass > 0.0 { moment / mass } else { DVec3::ZERO })
    }

    /// Puts the ice's weight on the body for the coming step.
    pub(crate) fn weigh(&self, world: &mut impl Burden) {
        let (mass, at) = self.iced();
        if mass.value() > 0.0
            && let Some(pose) = world.pose(self.body)
        {
            let weight = world.settings().gravity * mass.value();
            world.apply_force(self.body, weight, pose.transform_point(at));
        }
    }
}

impl RotorMount {
    /// Grows ice on the blades over `dt` in `icing`, at the speed they turn and fly at in `medium`, with their heaters
    /// taking `deice` off it, and gives what they throw off (`kn_aero_rotor::State::accrete`). Nothing if its carrier
    /// or shaft is not in the world.
    pub fn ice(
        &mut self,
        world: &World,
        medium: &Medium,
        icing: &Icing,
        deice: MetersPerSecond,
        dt: Seconds,
    ) -> Vec<Thrown> {
        let Some((motion, hub, angle)) = self.motion(world, medium, None) else { return Vec::new() };
        let shed = self.state.accrete(&self.rotor, icing, &motion, deice, dt);
        let spacing = core::f64::consts::TAU / f64::from(self.rotor.blade.count.max(1));
        let out = |s: kn_aero_rotor::Shed| {
            let (sin, cos) = kn_math::det::sin_cos(angle + spacing * f64::from(s.blade));
            let arm = DVec3::new(cos, sin, 0.0) * s.radius.value();
            let turning = motion.rate + DVec3::Z * motion.spin.value();
            Thrown {
                mass: s.mass,
                at: hub.transform_point(arm),
                velocity: medium.wind + hub.rotation * (turning.cross(arm) - motion.air),
            }
        };
        shed.into_iter().map(out).collect()
    }
}

#[cfg(test)]
mod tests;
