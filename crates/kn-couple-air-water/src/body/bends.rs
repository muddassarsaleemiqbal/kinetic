//! A body's wings that bend and twist on their spars ([`kn_aero_surface::flex`]): what their bending adds to the air each strip meets, and how the body
//! throws them.

use kn_aero_surface::{Flex, Root, Spar};
use kn_math::DVec3;
use kn_physics::{MassProperties, Pose};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use super::{AeroBody, Mounted};

/// One wing's bending.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Bends {
    /// Which of the body's wings it is.
    wing: usize,
    flex: Flex,
    /// Where along each half it is thrown, the wing's axes, and how fast the body went there at the last step, world.
    arms: [DVec3; 2],
    was: Option<[DVec3; 2]>,
}

impl Bends {
    /// Adds what the bending adds to each strip's air to `extra`, the body's axes.
    pub(super) fn blow(&self, wings: &[Mounted], extra: &mut [Vec<DVec3>]) {
        let (Some(m), Some(extra)) = (wings.get(self.wing), extra.get_mut(self.wing)) else { return };
        for (i, v) in extra.iter_mut().enumerate() {
            *v += m.turn * (m.wing.normal(i) * self.flex.adds(i));
        }
    }

    /// After its wing was solved: `dt` on, the body at `pose` going at `(v, w)` in `gravity`. A half past what it holds comes off.
    pub(super) fn step(
        &mut self,
        wings: &mut [Mounted],
        (pose, (v, w), gravity): (Pose, (DVec3, DVec3), DVec3),
        own: &MassProperties,
        density: KilogramsPerCubicMeter,
        dt: Seconds,
    ) {
        let Some(m) = wings.get_mut(self.wing) else { return };
        let up = pose.rotation * m.turn * DVec3::Z;
        let at = self.arms.map(|a| m.origin + m.turn * a);
        let goes = at.map(|a| v + w.cross(pose.rotation * a));
        let was = self.was.replace(goes).unwrap_or(goes);
        let thrown = |k: usize| {
            let (now, then) = (goes.get(k).copied().unwrap_or(v), was.get(k).copied().unwrap_or(v));
            ((now - then) / dt.value().max(1e-9) - gravity).dot(up)
        };
        // It rolls about the wing's chord.
        let chord = m.turn * DVec3::X;
        let root = Root { lifted: [thrown(0), thrown(1)], mass: own.mass, rolls: spun(own, chord) };
        let before = self.flex.broken();
        self.flex.step(&m.wing, density, root, dt);
        for (half, (now, then)) in self.flex.broken().into_iter().zip(before).enumerate() {
            if now && !then {
                (0..m.wing.strips().len()).filter(|&i| self.flex.half(i) == half).for_each(|i| m.wing.tear(i));
            }
        }
    }
}

/// A body's moment of inertia about the unit axis `about`, its own axes, kg·m².
fn spun(own: &MassProperties, about: DVec3) -> f64 {
    own.inertia.iter().zip(about.to_array()).map(|(i, a)| i.value() * a * a).sum()
}

impl AeroBody {
    /// Its wing `wing` bends and twists from now on, its halves built as `spar` says and built in `root` from its middle.
    pub fn bend(&mut self, wing: usize, spar: Spar, root: Meters) {
        self.bends.retain(|b| b.wing != wing);
        let Some(m) = self.wings.get(wing) else { return };
        let flex = Flex::new(&m.wing, spar, root);
        let arms = flex.arms();
        self.bends.push(Bends { wing, flex, arms, was: None });
    }

    /// How its wing `wing` bends, where it does.
    #[must_use]
    pub fn bent(&self, wing: usize) -> Option<&Flex> {
        self.bends.iter().find(|b| b.wing == wing).map(|b| &b.flex)
    }

    /// Builds that wing's spar anew: a crack, a loose skin.
    pub fn weaken(&mut self, wing: usize, spar: Spar) {
        self.bends.iter_mut().filter(|b| b.wing == wing).for_each(|b| b.flex.weaken(spar));
    }
}

#[cfg(test)]
mod tests;
