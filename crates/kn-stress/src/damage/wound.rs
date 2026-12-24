//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1): two winches with the same rope and the same two tonnes on it, one wound under load when its rope
//! was put on, the other by hand ([`kn_couple_rigging::Winding`]).
//!
//! Both hoist by two turns, lower, and run on for a while after the load stands on the floor, as a careless winchman does; then they hoist again. On the second each loaded turn sinks
//! between the slack ones under it: its load falls 65 mm and is snatched at three times its weight. Both ropes are drawn into a kink by the
//! loops that lay loose, and are left with about half of their strength there, or a third where one was crushed too.

use kn_couple_rigging::{Cable, Make, Winding};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    Anchor, BodyDesc, BodyId, Drive, Drum, JointDesc, JointId, JointKind, JointMotion, Material, Pose, RopeDesc, Sense,
    Settings, Shape, World,
};
use kn_units::{Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

/// The barrel's radius and width, m, the rope's diameter, and what is on the drum: a layer of four turns and three more.
const BARREL: (f64, f64) = (0.2, 0.048);
const ROPE: f64 = 0.012;
const SPOOLED: f64 = 9.0;
/// How high the drums stand, m, how far apart, a load's side, m, and its mass, kg.
const HIGH: f64 = 5.0;
const APART: f64 = 2.0;
const SIDE: f64 = 0.6;
const LOAD: f64 = 2000.0;
/// What each rope was put on with, N.
const PUT_ON: [f64; 2] = [5_000.0, 100.0];
/// How fast the drums turn, rad/s, what holds them to it, N·m·s, and the work: hoist, lower and run on, s, over and over.
const TURNS: f64 = 0.6;
const HOLDS: f64 = 1e7;
const HOISTS: f64 = 24.0;
const LOWERS: f64 = 31.0;
const FRAME: f64 = 1.0 / 60.0;

/// What the station shows, each for the rope wound under load and the one wound by hand.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wound {
    /// How high the loads hang, m.
    pub high: [f64; 2],
    /// The hardest snatch each rope took, N.
    pub snatch: [f64; 2],
    /// How many turns have sunk, and the kinks.
    pub harm: [(u32, u32); 2],
    /// What is left of its strength, N.
    pub bears: [f64; 2],
}

/// The winches.
pub struct Winches {
    world: World,
    lines: Vec<(JointId, BodyId, Cable, Winding)>,
    clock: f64,
    shown: Wound,
}

impl Winches {
    /// The loads on the floor, their ropes just tight; `None` if the world refused one.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(6.0, 0.2, 8.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let make = Make::wire(Meters::new(ROPE));
        let across = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let mut lines = Vec::new();
        for (z, put_on) in [-0.5 * APART, 0.5 * APART].into_iter().zip(PUT_ON) {
            let at = DVec3::new(0.0, HIGH, z);
            let beam = Shape::cuboid(DVec3::new(0.2, 0.2, 0.2));
            let beam = world.add_body(&BodyDesc::fixed(beam, Material::STEEL, Pose::at(at))).ok()?;
            let barrel = Shape::Cylinder { half_length: Meters::new(0.5 * BARREL.1), radius: Meters::new(BARREL.0) };
            let drum = world.add_body(&BodyDesc::dynamic(barrel, Material::STEEL, Pose::new(at, across))).ok()?;
            world.ignore_contacts(beam, drum);
            let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
            (hinge.frame_parent, hinge.frame_child) = (across, DQuat::IDENTITY);
            let hinge = world.add_joint(beam, drum, &hinge).ok()?;
            let shape = Shape::cuboid(DVec3::splat(SIDE));
            let density = Kilograms::new(LOAD) / shape.volume();
            let radius = BARREL.0 + 0.5 * ROPE;
            let stands = Pose::at(DVec3::new(radius, 0.5 * SIDE, z));
            let of = Material { density, ..Material::STEEL };
            let load = world.add_body(&BodyDesc::dynamic(shape, of, stands)).ok()?;
            let rim = Drum {
                centre: DVec3::ZERO,
                axis: DVec3::X,
                radius: Meters::new(radius),
                width: Meters::new(BARREL.1),
                spooled: Meters::new(SPOOLED),
                sense: Sense::Negative,
            };
            let desc = RopeDesc {
                start: (drum, Anchor::Drum(rim)),
                sheaves: Vec::new(),
                end: (load, DVec3::Y * (0.5 * SIDE)),
                diameter: make.diameter,
                mass: make.mass,
                stiffness: make.stiffness,
                retardation: Seconds::new(0.01),
                tension: Newtons::new(500.0),
            };
            let cable = Cable::new(world.add_rope(&desc).ok()?, make, Vec::new());
            let winding = Winding::new(&world, &cable, &rim, Newtons::new(put_on))?;
            lines.push((hinge, load, cable, winding));
        }
        Some(Self { world, lines, clock: 0.0, shown: Wound::default() })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One frame of the work.
    pub fn frame(&mut self) {
        self.clock += FRAME;
        let pace = if self.clock.rem_euclid(HOISTS + LOWERS) < HOISTS { TURNS } else { -TURNS };
        let torque = NewtonMeters::new(HOLDS * pace);
        for _ in 0..4 {
            for (hinge, ..) in &self.lines {
                let damping = NewtonMeterSecondsPerRadian::new(HOLDS);
                self.world.set_joint_drive(*hinge, Drive::Torque { torque, damping });
            }
            self.world.step();
            for ((_, _, cable, winding), snatch) in self.lines.iter_mut().zip(&mut self.shown.snatch) {
                winding.step(&mut self.world, cable);
                cable.step(&mut self.world);
                let pull = self.world.rope_tension(cable.rope, 0).map_or(0.0, Newtons::value);
                *snatch = snatch.max(pull);
            }
        }
        for (k, (_, load, cable, winding)) in self.lines.iter().enumerate() {
            let high = self.world.pose(*load).map_or(0.0, |p| p.position.y - 0.5 * SIDE);
            let shown = &mut self.shown;
            let places = (shown.high.get_mut(k), shown.harm.get_mut(k), shown.bears.get_mut(k));
            if let (Some(h), Some(harm), Some(bears)) = places {
                (*h, *harm, *bears) = (high, winding.harm(), cable.bears().value());
            }
        }
    }

    /// Where each drum's middle is, and how far it has turned about x, rad, and how fast, rad/s.
    #[must_use]
    pub fn drums(&self) -> Vec<(DVec3, [f64; 2])> {
        let drum = |(hinge, ..): &(JointId, BodyId, Cable, Winding)| {
            let (_, drum) = self.world.joint_bodies(*hinge)?;
            match self.world.joint_motion(*hinge)? {
                JointMotion::Turning { angle, rate } => {
                    Some((self.world.pose(drum)?.position, [angle.value(), rate.value()]))
                }
                _ => None,
            }
        };
        self.lines.iter().filter_map(drum).collect()
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Wound {
        self.shown
    }

    /// What no body shows, as boxes: the ropes.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let hung = self.lines.iter().filter_map(|(_, _, cable, _)| {
            let (a, b) = self.world.rope_span(cable.rope, 0)?;
            let turn = DQuat::from_rotation_arc(DVec3::X, (b - a).normalize_or_zero());
            Some((DVec3::new((b - a).length(), ROPE, ROPE), Pose::new((a + b) * 0.5, turn)))
        });
        hung.collect()
    }
}

#[cfg(test)]
mod tests {
    use super::{HOISTS, LOAD, LOWERS, Winches};

    /// Hoisted once, the ropes differ by the turns that sank, `2π · 12 mm · √3/2` each, and by a snatch; once the drums have run on, both are kinked and left with half of their strength, or a third where
    /// a turn had been crushed.
    #[test]
    fn a_load_wound_over_slack_turns_sinks_between_them() {
        let mut s = Winches::new().unwrap();
        let run = |s: &mut Winches, seconds: f64| {
            let end = s.clock + seconds;
            while s.clock < end {
                s.frame();
            }
            println!("{:?}", s.standing());
            s.standing()
        };
        let up = run(&mut s, HOISTS);
        let [(0, 0), (sunk, 0)] = up.harm else { panic!("{up:?}") };
        assert!(sunk >= 1 && (up.high[0] - up.high[1] - 0.0653 * f64::from(sunk)).abs() < 0.015);
        assert!(up.snatch[0] < 1.4 * LOAD * 9.81 && up.snatch[1] > 2.0 * LOAD * 9.81);
        let again = run(&mut s, LOWERS + HOISTS);
        assert!(again.harm.iter().all(|h| h.1 == 1));
        assert!((again.bears[0] / 90.7e3 - 0.53).abs() < 0.02 && again.bears[1] < again.bears[0], "{again:?}");
        assert_eq!(s.world().faults(), 0);
    }
}
