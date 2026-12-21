//! A welded steel joint over a fire (`damage-wear-impacts.md` §7.2, IMP-07): its steel heats in the gas round it
//! ([`kn_fire::Member`], EN 1993-1-2 §4.2.5.1) and its weld's strength falls with it, the yield and ultimate strengths
//! by `k_y,θ` and the modulus by `k_E,θ` (Table 3.1), so the world breaks it the step its load passes what is left.
//! The ultimate falls with the yield: above 400 °C EN 1993-1-2 takes the strength at 2 % strain, with no hardening
//! left, as the steel's effective yield.

use kn_fire::{Exposure, modulus_reduction, yield_reduction};
use kn_physics::{JointId, Member, World};
use kn_units::{Pascals, Seconds};

/// A welded joint over a fire.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SteelJoint {
    /// The joint.
    pub joint: JointId,
    /// Its member cold.
    pub cold: Member,
    /// Its steel heating.
    pub steel: kn_fire::Member,
}

impl SteelJoint {
    /// Heats its steel for `dt` in `exposure`, from `time` since ignition, and gives the world its weld as it now
    /// stands. Gives `false` once the world refuses it (the weld has broken).
    pub fn heat(&mut self, world: &mut World, exposure: Exposure, time: Seconds, dt: Seconds) -> bool {
        self.steel.heat(exposure, time, dt);
        let (ky, ke) = (yield_reduction(self.steel.temperature), modulus_reduction(self.steel.temperature));
        // Never quite zero: the world refuses a member of no strength, and past 1200 °C the weld has long broken.
        let (ky, ke) = (ky.max(1e-6), ke.max(1e-6));
        let mut member = self.cold;
        let m = &mut member.material;
        m.yield_strength = Pascals::new(self.cold.material.yield_strength.value() * ky);
        m.ultimate_strength = Pascals::new(self.cold.material.ultimate_strength.value() * ky);
        m.youngs_modulus = Pascals::new(self.cold.material.youngs_modulus.value() * ke);
        world.set_joint_member(self.joint, member)
    }
}

#[cfg(test)]
mod tests;
