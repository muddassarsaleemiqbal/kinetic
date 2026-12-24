//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1; `damage-wear-structure.md` §2.2): what does not yield breaks, and
//! breaks where it is pulled ([`kn_structure::Section::stress`] by Rankine's rule).
//!
//! From a post stand three arms of one section, 30 mm wide and 40 deep: structural steel, grey cast iron and plain concrete, each pushed down harder and
//! harder at its tip. The concrete is off almost at once and the iron goes in one crack, at its tensile strength, having hardly moved. The steel
//! bends and goes on bending. Beside them two short posts, of iron and of concrete, are pressed end on between plates, and there bear three and ten times
//! the stress that broke their arms.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, Settings, Shape, World};
use kn_structure::{Ductility, JointLoad, Member, Section};
use kn_units::Meters;

use super::rams::ram;

/// A frame, s, and the arms' length and section, m.
const FRAME: f64 = 1.0 / 60.0;
const ARM: f64 = 0.5;
const SECTION: (f64, f64) = (0.040, 0.030);
/// How fast the push on an arm grows, as a share of what its elastic root would break at a second, and the greatest push, over that.
const GROWS: f64 = 0.1;
/// The jacks' oil, N·s/m.
const OIL: f64 = 300.0;
/// How high the arms stand, m, and where along the post.
const HIGH: f64 = 1.5;
const PLACES: [f64; 3] = [-0.5, 0.0, 0.5];
const METALS: [Material; 3] = [Material::STEEL, Material::IRON, Material::CONCRETE];

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Snapped {
    /// The push on each arm, N: steel, iron, concrete.
    pub push: [f64; 3],
    /// How far each one's tip has gone down, m.
    pub down: [f64; 3],
    /// The push each broke at, N, once it has.
    pub broke_at: [Option<f64>; 3],
    /// What presses the two posts, Pa, and what crushed each once it has: iron, concrete.
    pub pressed: f64,
    /// What crushed each post, Pa.
    pub crushed_at: [Option<f64>; 2],
}

/// The station.
pub struct Snapping {
    world: World,
    arms: Vec<(BodyId, JointId, f64)>,
    shown: Snapped,
}

/// The section, its deep side up.
const fn section() -> Section {
    Section::Rectangle { y: Meters::new(SECTION.0), z: Meters::new(SECTION.1) }
}

/// The push at the tip that brings an arm of `m` to its ultimate strength at its root, elastic: `f b h² / (6 L)`.
fn breaks(m: &Material) -> f64 {
    m.ultimate_strength.value() * SECTION.1 * SECTION.0 * SECTION.0 / (6.0 * ARM)
}

impl Snapping {
    /// The arms on their post; `None` if the world refused some.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(6.0, 0.2, 5.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let post = Shape::cuboid(DVec3::new(0.3, 1.9, 1.6));
        let post = world.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::Y * 0.95))).ok()?;
        let mut arms = Vec::new();
        for (metal, z) in METALS.into_iter().zip(PLACES) {
            let shape = Shape::cuboid(DVec3::new(ARM, SECTION.0, SECTION.1));
            let root = DVec3::new(0.15, HIGH - 0.95, z);
            let at = DVec3::new(0.15 + 0.5 * ARM + 0.005, HIGH, z);
            let arm = world.add_body(&BodyDesc::dynamic(shape, metal, Pose::at(at))).ok()?;
            world.ignore_contacts(post, arm);
            let weld = JointDesc::new(JointKind::Fixed, root, DVec3::X * (-0.5 * ARM - 0.005), DVec3::X);
            let weld = weld.with_member(Member { section: section(), material: metal });
            let weld = world.add_joint(post, arm, &weld).ok()?;
            if metal.crushes.is_none() {
                world.set_joint_ductility(weld, Some(Ductility::S355));
            }
            arms.push((arm, weld, breaks(&metal)));
        }
        Some(Self { world, arms, shown: Snapped::default() })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One frame of the jacks.
    pub fn frame(&mut self) {
        let shown = &mut self.shown;
        for _ in 0..4 {
            for (k, (arm, _, whole)) in self.arms.iter().enumerate() {
                let (Some(push), Some(None), Some(pose)) =
                    (shown.push.get_mut(k), shown.broke_at.get(k), self.world.pose(*arm))
                else {
                    continue;
                };
                // The steel's jack stops when its arm is far down.
                if shown.down.get(k).is_some_and(|d| *d < 0.08) {
                    *push += GROWS * whole * FRAME / 4.0;
                }
                let tip = pose.rotation * (DVec3::X * (0.5 * ARM));
                let falls = self.world.velocity(*arm).map_or(DVec3::ZERO, |(v, w)| v + w.cross(tip));
                self.world.apply_force(*arm, DVec3::Y * -*push - falls * OIL, pose.position + tip);
            }
            self.world.step();
        }
        for (k, (arm, weld, _)) in self.arms.iter().enumerate() {
            let push = shown.push.get(k).copied().unwrap_or(0.0);
            let whole = !self.world.is_broken(*weld);
            if let (Some(broke @ None), false) = (shown.broke_at.get_mut(k), whole) {
                *broke = Some(push);
            }
            if let (Some(down), Some(pose), true) = (shown.down.get_mut(k), self.world.pose(*arm), whole) {
                *down = HIGH - (pose.position + pose.rotation * (DVec3::X * (0.5 * ARM))).y;
            }
        }
        // The posts between their plates: end on, they carry one stress.
        shown.pressed += 10e6 * FRAME;
        let area = section().area().value();
        for (crushed, metal) in shown.crushed_at.iter_mut().zip([Material::IRON, Material::CONCRETE]) {
            let load = JointLoad { force: DVec3::X * (-shown.pressed * area), moment: DVec3::ZERO };
            if crushed.is_none() && section().stress(&load, &metal).utilisation >= 1.0 {
                *crushed = Some(shown.pressed);
            }
        }
    }

    /// The rams on the arms' tips and on the posts: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let arms = self.arms.iter().zip(self.shown.broke_at).zip(PLACES).map(|(((arm, ..), broke), z)| {
            let end = DVec3::new(0.5 * ARM - 0.02, 0.5 * SECTION.0 + 0.02, 0.0);
            let eye = self.world.pose(*arm).filter(|_| broke.is_none()).map(|p| p.transform_point(end));
            ram(DVec3::new(0.135 + ARM, HIGH + 0.9, z), eye, DVec3::NEG_Y)
        });
        let posts = self.shown.crushed_at.iter().zip([-0.4, 0.4]).map(|(crushed, z)| {
            let tall = if crushed.is_some() { 0.05 } else { 0.5 };
            ram(DVec3::new(-0.9, HIGH + 0.9, z), Some(DVec3::new(-0.9, 0.21 + tall, z)), DVec3::NEG_Y)
        });
        arms.chain(posts).collect()
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Snapped {
        self.shown
    }

    /// The posts and the plates they stand between, as boxes; a crushed one lies in a low heap.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for (crushed, z) in self.shown.crushed_at.iter().zip([-0.4, 0.4]) {
            let foot = DVec3::new(-0.9, 0.0, z);
            let tall = if crushed.is_some() { 0.05 } else { 0.5 };
            let wide = if crushed.is_some() { 0.3 } else { 0.12 };
            out.push((DVec3::new(0.4, 0.1, 0.4), Pose::at(foot + DVec3::Y * 0.06)));
            out.push((DVec3::new(wide, tall, wide), Pose::at(foot + DVec3::Y * (0.11 + 0.5 * tall))));
            out.push((DVec3::new(0.3, 0.08, 0.3), Pose::at(foot + DVec3::Y * (0.15 + tall))));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand, `f b h² / (6 L)`: the iron arm breaks at 4.0 kN and the concrete one at 46 N, less half its own 14 N, neither having gone down by as much as a centimetre. The steel one yields
    /// at 5.7 to 8.5 kN and bends down a hand's breadth without breaking. The posts bear 840 and 30 MPa.
    #[test]
    fn iron_snaps_where_steel_bends() {
        let mut s = Snapping::new().unwrap();
        let mut last = [0.0; 3];
        for _ in 0..60 * 90 {
            s.frame();
            let r = s.standing();
            for (l, (d, b)) in last.iter_mut().zip(r.down.into_iter().zip(r.broke_at)) {
                if b.is_none() {
                    *l = d;
                }
            }
        }
        let r = s.standing();
        println!("{r:?} {last:?}");
        let [steel, iron, concrete] = r.broke_at;
        assert!(steel.is_none() && r.down[0] > 0.07);
        for (got, hand) in [(iron, 3_950.0), (concrete, 39.4)] {
            assert!((got.unwrap() / hand - 1.0).abs() < 0.03, "{got:?} {hand}");
        }
        assert!(last[1] < 0.01 && last[2] < 0.01, "{last:?}");
        let [iron, concrete] = r.crushed_at.map(|c| c.unwrap() / 1e6);
        assert!((iron - 840.0).abs() < 2.0 && (concrete - 30.0).abs() < 1.0, "{iron} {concrete}");
    }
}
