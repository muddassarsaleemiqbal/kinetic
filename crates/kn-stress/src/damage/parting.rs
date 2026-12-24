//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1): three ropes, 16 tonnes strong when new, drawn between a post and a block until they part and
//! whip back ([`kn_couple_rigging::Cable`]).
//!
//! A new 16 mm wire rope, the same with nine tenths of its bends over a sheave behind it, and a 28 mm nylon one. The worn one goes at a third of the pull. The wire's ends
//! come back at 48 m/s; the nylon, a third longer by then, holds twenty times the work, and its ends come at 240.

use kn_couple_rigging::{Cable, Make, Parted};
use kn_math::{DQuat, DVec3};
use kn_physics::{Anchor, BodyDesc, BodyId, Material, Pose, RopeDesc, Settings, Shape, World};
use kn_units::{Meters, Newtons, Seconds};

use super::rams::ram;

/// A frame, s, and how fast the pulls grow, N/s.
const FRAME: f64 = 1.0 / 60.0;
const GROWS: f64 = 8e3;
/// How far a block stands from its post, m, how far one rope from the next, and how high they run.
const LONG: f64 = 4.0;
const APART: f64 = 1.5;
const HIGH: f64 = 0.8;
/// The share of its bends the worn one has used.
const USED: f64 = 0.9;
/// How many ropes there are.
pub const ROPES: usize = 3;

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Whipped {
    /// The pull on each, N.
    pub pull: f64,
    /// The pull each parted at, N, how fast its ends flew, m/s, and with what work, J, once it has: new wire, worn wire, nylon.
    pub parted: [Option<[f64; 3]>; ROPES],
}

/// The ropes, their posts and their blocks.
pub struct Parting {
    world: World,
    ropes: Vec<(BodyId, Cable, Make)>,
    shown: Whipped,
}

impl Parting {
    /// The ropes laid; `None` if the world refused one.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(30.0, 0.2, 8.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let wire = Make::wire(Meters::new(0.016));
        let nylon = Make::nylon(Meters::new(0.028));
        let mut ropes = Vec::new();
        for (make, used, z) in [(wire, 0.0, -APART), (wire, USED, 0.0), (nylon, 0.0, APART)] {
            let at = |x: f64| DVec3::new(x, HIGH, z);
            let post = Shape::cuboid(DVec3::new(0.3, 2.0 * HIGH, 0.3));
            let post = world.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at(-0.5 * LONG)))).ok()?;
            let block = Shape::cuboid(DVec3::new(0.4, 2.0 * HIGH, 0.4));
            let block = world.add_body(&BodyDesc::dynamic(block, Material::STEEL, Pose::at(at(0.5 * LONG)))).ok()?;
            let rope = world
                .add_rope(&RopeDesc {
                    start: (post, Anchor::Point(DVec3::X * 0.15)),
                    sheaves: Vec::new(),
                    end: (block, DVec3::X * -0.2),
                    diameter: make.diameter,
                    mass: make.mass,
                    stiffness: make.stiffness,
                    retardation: Seconds::new(0.01),
                    tension: Newtons::new(500.0),
                })
                .ok()?;
            let mut cable = Cable::new(rope, make, Vec::new());
            cable.age(&world, used);
            ropes.push((block, cable, make));
        }
        Some(Self { world, ropes, shown: Whipped::default() })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One frame: each drawn a little harder.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.shown.pull += GROWS * FRAME / 4.0;
            for ((block, _, _), parted) in self.ropes.iter().zip(self.shown.parted) {
                if parted.is_none()
                    && let Some(pose) = self.world.pose(*block)
                {
                    self.world.apply_force(*block, DVec3::X * self.shown.pull, pose.position);
                }
            }
            self.world.step();
            for ((_, cable, _), parted) in self.ropes.iter_mut().zip(&mut self.shown.parted) {
                if let Some(Parted { pull, speed, work, .. }) = cable.step(&mut self.world) {
                    *parted = Some([pull.value(), speed.value(), work.value()]);
                }
            }
        }
    }

    /// The rams that draw the blocks: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let blocks = self.ropes.iter().zip([-APART, 0.0, APART]);
        blocks
            .map(|((block, ..), z)| {
                let eye = self.world.pose(*block).map(|p| p.transform_point(DVec3::X * 0.22));
                ram(DVec3::new(0.5 * LONG + 2.6, HIGH, z), eye, DVec3::NEG_X)
            })
            .collect()
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Whipped {
        self.shown
    }

    /// What no body shows, as boxes: the ropes that hold.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let whole = self.ropes.iter().filter_map(|(_, cable, make)| {
            let (a, b) = self.world.rope_span(cable.rope, 0)?;
            let run = b - a;
            let turn = DQuat::from_rotation_arc(DVec3::X, run.normalize_or_zero());
            let across = make.diameter.value();
            Some((DVec3::new(run.length(), across, across), Pose::new((a + b) * 0.5, turn)))
        });
        whole.collect()
    }
}

#[cfg(test)]
mod tests {
    use super::Parting;

    /// The worn wire at 0.344 of 161 kN, the new one at all of it, and the nylon at 165; the blocks, let go, are stopped by the floor, and the solver holds.
    #[test]
    fn each_rope_parts_at_what_is_left_of_it() {
        let mut s = Parting::new().unwrap();
        for _ in 0..60 * 23 {
            s.frame();
        }
        let shown = s.standing();
        println!("{shown:?}");
        let [new, worn, nylon] = shown.parted.map(Option::unwrap);
        for (one, pull, speed) in [(new, 161.3e3, 48.3), (worn, 55.5e3, 16.6), (nylon, 164.6e3, 245.0)] {
            assert!((one[0] / pull - 1.0).abs() < 0.03 && (one[1] / speed - 1.0).abs() < 0.04, "{shown:?}");
        }
        assert!(nylon[2] > 12.0 * new[2]);
        assert_eq!(s.world().faults(), 0);
    }
}
