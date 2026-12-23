//! Two who work a lever: at a jack and at a nut.

use kn_couple_machines::hand_tools::{Jack, JackSpec, Spanner};
use kn_couple_person::Person;
use kn_couple_person::haul::{Ask, Haul};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, Shape, World};
use kn_structure::{Bolt, Nut};
use kn_units::{KilogramsPerCubicMeter, Meters, NewtonMeters, NewtonsPerMeter, Pascals, Radians, SquareMeters};

use crate::person::walker::SiteError;
use crate::rig::cylinder;

use super::{STARTS, fixed, person};

/// A worker at a lever that is hinged ahead of them and points back at them: down is the working stroke, up the way back.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Work {
    /// The body.
    pub person: Person,
    /// The hands.
    pub hands: Haul,
    lever: BodyId,
    /// Its angle at the top of the stroke and at the bottom, rad, worked down being more; how fast the hands go down and up, m/s; and the most they push with.
    range: [f64; 2],
    pace: [f64; 2],
    most: f64,
    down: bool,
    /// Strokes made.
    pub strokes: u32,
    time: f64,
}

/// A lever to be made: where its pivot is, how long and how thick it is, its angle above the horizontal at the top of the stroke and at the bottom.
struct LeverAt {
    pivot: DVec3,
    long: f64,
    radius: f64,
    above: [f64; 2],
}

impl LeverAt {
    /// The lever's rotation at `above`: its own x points along it from the pivot toward the worker.
    fn turned(above: f64) -> DQuat {
        // From −x, up by `above`: about z, −x goes down as the angle grows.
        DQuat::from_rotation_z(-above) * DQuat::from_rotation_y(core::f64::consts::PI)
    }

    /// The lever, hinged on `base`, standing at the bottom of its stroke.
    fn build(&self, world: &mut World, base: BodyId, group: u32) -> Result<(BodyId, JointId), SiteError> {
        let rotation = Self::turned(self.above[1]);
        let centre = self.pivot + rotation * DVec3::X * (0.5 * self.long);
        let mut desc =
            BodyDesc::dynamic(cylinder(self.radius, self.long), Material::STEEL, Pose::new(centre, rotation));
        desc.material.friction = 0.4;
        let lever = world.add_body(&desc).map_err(|_| SiteError)?;
        world.set_group(lever, group);
        let on = world.pose(base).ok_or(SiteError)?;
        let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
        hinge.anchor_parent = on.inverse().transform_point(self.pivot);
        hinge.anchor_child = DVec3::NEG_X * (0.5 * self.long);
        hinge.frame_child = rotation.inverse() * on.rotation * hinge.frame_parent;
        let joint = world.add_joint(base, lever, &hinge).map_err(|_| SiteError)?;
        Ok((lever, joint))
    }
}

/// How far a lever has gone down from the horizontal, rad: up above it is less than nothing.
fn angle(world: &World, lever: BodyId) -> f64 {
    let along = world.pose(lever).map_or(DVec3::NEG_X, |p| p.rotation * DVec3::X);
    det::atan2(-along.y, -along.x)
}

impl Work {
    /// Works the lever, or stands with the hands on it if `works` is false; `lets_go` of it altogether.
    fn step(&mut self, world: &mut World, works: bool, lets_go: bool) {
        self.time += world.settings().step.value();
        let mut posture = self.person.balance_posture(world, DVec3::X);
        if lets_go {
            self.hands.let_go(world, &mut self.person, DVec3::X);
        } else if self.time >= STARTS {
            let at = angle(world, self.lever);
            if self.down && at >= self.range[1] {
                self.down = false;
                self.strokes += 1;
            } else if !self.down && at <= self.range[0] {
                self.down = true;
            }
            let along = world.pose(self.lever).map_or(DVec3::NEG_Y, |p| p.rotation * DVec3::X).cross(DVec3::NEG_Z);
            let ask = works.then_some(if self.down {
                Ask { along, pace: self.pace[0], most: self.most }
            } else {
                Ask { along: -along, pace: self.pace[1], most: self.most }
            });
            self.hands.step(world, &mut self.person, DVec3::X, ask, &mut posture);
        }
        self.person.hold(world, &posture);
    }
}

/// The trailer: its size, its mass, kg, how far its axle is from the end that is jacked, m, and how high its floor is.
const TRAILER: DVec3 = DVec3::new(2.6, 0.5, 1.6);
const WEIGHS: f64 = 1_200.0;
const HEIGHT: f64 = 0.75;
/// How far the jack is to lift, m.
const LIFT: f64 = 0.06;
/// The jack's body and its ram, m, and how far the lever's pivot is ahead of the worker's ankles and how high.
const BASE: DVec3 = DVec3::new(0.16, 0.66, 0.14);
const RAM: f64 = 0.015;
const PIVOT: [f64; 2] = [1.42, 0.40];

/// One pumps up a trailer's end.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Jacking {
    /// The worker.
    pub work: Work,
    /// The jack.
    pub jack: Jack,
    ram: (BodyId, f64),
    trailer: BodyId,
}

/// What the jack's worker feels and does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Jacked {
    /// How far the ram is out, mm, and the oil's pressure under it, bar.
    pub out: f64,
    /// See `out`.
    pub pressure: f64,
    /// What the hands push the lever with, N.
    pub push: f64,
    /// Strokes made.
    pub strokes: u32,
    /// What the ram carries, kN.
    pub load: f64,
    /// Whether it is being let down.
    pub open: bool,
}

impl Jacking {
    /// The worker at `at`, facing +x, the jack before them and a trailer's end over it.
    pub(super) fn new(world: &mut World, at: DVec3, group: u32) -> Result<Self, SiteError> {
        let person = person(world, at, group)?;
        let ahead = person.ankles(world).ok_or(SiteError)?.x;
        let pivot = DVec3::new(ahead + PIVOT[0], at.y + PIVOT[1], at.z);
        let foot = DVec3::new(pivot.x + 0.5 * BASE.x + 0.02, at.y, at.z);
        let base = fixed(world, BASE, foot + DVec3::Y * (0.5 * BASE.y), group)?;
        let long = BASE.y - 0.02;
        let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let head = foot.y + HEIGHT;
        let ram_at = DVec3::new(foot.x, head - 0.5 * long, foot.z);
        let ram = world.add_body(&BodyDesc::dynamic(cylinder(RAM, long), Material::STEEL, Pose::new(ram_at, upright)));
        let ram = ram.map_err(|_| SiteError)?;
        world.set_group(ram, group);
        let on = world.pose(base).ok_or(SiteError)?;
        let mut slide = JointDesc::new(JointKind::Slider { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Y);
        slide.anchor_parent = ram_at - on.position;
        slide.frame_child = upright.inverse() * slide.frame_parent;
        world.add_joint(base, ram, &slide).map_err(|_| SiteError)?;
        // The trailer's end over the ram, its axle at the far end.
        let centre = DVec3::new(foot.x + 0.5 * TRAILER.x - 0.1, head + 0.5 * TRAILER.y + 1e-3, foot.z);
        let density = WEIGHS / (TRAILER.x * TRAILER.y * TRAILER.z);
        let made = Material { density: KilogramsPerCubicMeter::new(density), ..Material::STEEL };
        let trailer = world.add_body(&BodyDesc::dynamic(Shape::cuboid(TRAILER), made, Pose::at(centre)));
        let trailer = trailer.map_err(|_| SiteError)?;
        let far = DVec3::new(centre.x + 0.5 * TRAILER.x, head, foot.z);
        let stand = fixed(
            world,
            DVec3::new(0.1, HEIGHT - 0.02, TRAILER.z),
            DVec3::new(far.x, foot.y + 0.5 * HEIGHT - 0.01, foot.z),
            0,
        )?;
        let mut axle = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, far - centre, DVec3::Z);
        axle.anchor_parent = far - world.pose(stand).ok_or(SiteError)?.position;
        world.add_joint(stand, trailer, &axle).map_err(|_| SiteError)?;
        let lever = LeverAt { pivot, long: 1.1, radius: 0.012, above: [40.0_f64.to_radians(), 22.0_f64.to_radians()] };
        let (handle, _) = lever.build(world, base, group)?;
        let grips = [-0.12, 0.12].map(|z| Some(DVec3::new(0.5 * lever.long, 0.0, -z)));
        let now = angle(world, handle);
        let jack = Jack::new(world, JackSpec::TWO_TONNES, (handle, ram, base), (DVec3::Z, Radians::new(now)));
        let work = Work {
            person,
            hands: Haul::new(handle, grips),
            lever: handle,
            range: lever.above.map(|a| -a),
            pace: [0.3, 0.4],
            most: 400.0,
            down: false,
            strokes: 0,
            time: 0.0,
        };
        Ok(Self { work, jack: jack.ok_or(SiteError)?, ram: (ram, ram_at.y), trailer })
    }

    /// How far the ram is out.
    #[must_use]
    pub fn out(&self, world: &World) -> Meters {
        Meters::new(world.pose(self.ram.0).map_or(0.0, |p| p.position.y - self.ram.1))
    }

    /// The trailer.
    #[must_use]
    pub const fn trailer(&self) -> BodyId {
        self.trailer
    }

    /// What there is to read.
    #[must_use]
    pub fn read(&self, world: &World) -> Jacked {
        let pressure = self.jack.pressure(world);
        Jacked {
            out: 1e3 * self.out(world).value(),
            pressure: 1e-5 * pressure.value(),
            push: self.work.hands.push(),
            strokes: self.work.strokes,
            load: 1e-3 * pressure.value() * self.jack.spec.ram.value(),
            open: self.jack.open,
        }
    }

    pub(super) fn control(&mut self, world: &mut World) {
        let out = self.out(world);
        let at = Radians::new(angle(world, self.work.lever));
        self.jack.step(world, at, out);
        let up = self.jack.open || out.value() >= LIFT;
        self.work.step(world, !up, up);
    }
}

/// The flange's nut: how far ahead of the ankles it is, m, and how high; and the wrench, m.
const NUT: [f64; 2] = [0.85, 1.02];
const WRENCH: f64 = 0.48;
/// What the wrench is set to, N·m: an M12 of class 8.8's.
const SET: f64 = 80.0;

/// One tightens a nut until the wrench clicks.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Tightening {
    /// The worker.
    pub work: Work,
    /// The wrench and the nut it is on.
    pub spanner: Spanner,
}

/// What the wrench's worker feels and does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tightened {
    /// The torque on the nut, N·m, and the bolt's pull, kN.
    pub torque: f64,
    /// See `torque`.
    pub pull: f64,
    /// What the hand pushes the wrench with, N.
    pub push: f64,
    /// Strokes made.
    pub strokes: u32,
    /// Whether the wrench has clicked.
    pub clicked: bool,
}

impl Tightening {
    /// The worker at `at`, facing +x, the flange before them.
    pub(super) fn new(world: &mut World, at: DVec3, group: u32) -> Result<Self, SiteError> {
        let person = person(world, at, group)?;
        let ahead = person.ankles(world).ok_or(SiteError)?.x;
        let shoulder = 0.18;
        let pivot = DVec3::new(ahead + NUT[0], at.y + NUT[1], at.z + shoulder);
        let post = fixed(
            world,
            DVec3::new(0.25, NUT[1] + 0.12, 0.05),
            DVec3::new(pivot.x, at.y + 0.5 * (NUT[1] + 0.12), pivot.z + 0.06),
            group,
        )?;
        let lever =
            LeverAt { pivot, long: WRENCH, radius: 0.011, above: [30.0_f64.to_radians(), -25.0_f64.to_radians()] };
        let (handle, _) = lever.build(world, post, group)?;
        let now = angle(world, handle);
        // An M12 of class 8.8 on 24 mm of steel, run on by hand.
        let bolt = Bolt {
            pitch: Meters::new(1.75e-3),
            pitch_diameter: Meters::new(10.863e-3),
            stress_area: SquareMeters::new(84.3e-6),
            head_radius: Meters::new(7.8e-3),
            thread_friction: 0.14,
            head_friction: 0.14,
            ultimate: Pascals::new(800e6),
            shear_factor: 0.6,
        };
        let nut = Nut::tightened(bolt, NewtonMeters::new(2.0), NewtonsPerMeter::new(3.0e8), Meters::new(10e-3));
        let axis = (DVec3::Z, Radians::new(now));
        let spanner = Spanner::new(world, (nut, NewtonMeters::new(SET)), (handle, post), axis).ok_or(SiteError)?;
        let work = Work {
            person,
            hands: Haul::new(handle, [None, Some(DVec3::X * (0.5 * WRENCH - 0.03))]),
            lever: handle,
            range: lever.above.map(|a| -a),
            pace: [0.3, 0.4],
            most: 350.0,
            down: false,
            strokes: 0,
            time: 0.0,
        };
        Ok(Self { work, spanner })
    }

    /// What there is to read.
    #[must_use]
    pub fn read(&self, world: &World) -> Tightened {
        Tightened {
            torque: self.spanner.torque(world).value(),
            pull: 1e-3 * self.spanner.nut.preload().value(),
            push: self.work.hands.push(),
            strokes: self.work.strokes,
            clicked: self.spanner.clicked(),
        }
    }

    pub(super) fn control(&mut self, world: &mut World) {
        self.spanner.step(world, Radians::new(angle(world, self.work.lever)));
        let done = self.spanner.clicked();
        self.work.step(world, !done, done);
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{alone, stands};
    use super::*;

    /// The jack's worker has the trailer's end 60 mm up in ten strokes, 6.5 mm each, and lets go; the oil stands at the end's share of the weight over the ram, and the hands push the lever with that over its
    /// leverage. The release valve opened, it comes down again, and they stand.
    #[test]
    fn a_trailer_is_jacked_up_by_hand() {
        let (mut world, mut jack) = alone(Jacking::new);
        let (mut pushed, mut strokes) = ([0.0_f64; 2], 0);
        let mut run = |world: &mut World, jack: &mut Jacking, steps: u32| {
            for _ in 0..steps {
                let out = jack.out(world).value();
                jack.control(world);
                world.step();
                // While the ram goes up at half its pace or more; as a stroke turns round, the hands stop the lever's swing too.
                if jack.out(world).value() - out > 1e-5 {
                    pushed = [pushed[0] + jack.read(world).push, pushed[1] + 1.0];
                }
                assert!(stands(&jack.work.person, world));
            }
            jack.read(world)
        };
        let up = run(&mut world, &mut jack, 240 * 32);
        strokes += up.strokes;
        jack.jack.open = true;
        let down = run(&mut world, &mut jack, 240 * 12);
        let mean = pushed[0] / pushed[1];
        println!("{up:?} {down:?}, pushed with {mean:.0} N as it rose");
        // The end that is jacked is 0.1 m inside the trailer's own.
        let load = 1e-3 * WEIGHS * 9.806_65 * 0.5 * TRAILER.x / (TRAILER.x - 0.1);
        assert!((up.out - 1e3 * LIFT).abs() < 5.0 && (up.load / load - 1.0).abs() < 0.03, "{up:?} against {load}");
        assert!((8..=12).contains(&strokes));
        let spec = jack.jack.spec;
        let lever = 1e3 * load / spec.ram.value() * spec.pump.value() * spec.arm.value() / (1.1 - 0.02);
        assert!((mean / lever - 1.0).abs() < 0.15, "{mean} against {lever}");
        assert!(down.out < 1.0, "{down:?}");
    }

    /// The other tightens the nut until the wrench clicks at its 80 N·m: the bolt then pulls with what that torque makes of it, and they let go and stand.
    #[test]
    fn a_nut_is_tightened_until_it_clicks() {
        let (mut world, mut nut) = alone(Tightening::new);
        let mut most = 0.0_f64;
        for _ in 0..240 * 10 {
            nut.control(&mut world);
            world.step();
            most = most.max(nut.read(&world).push);
            assert!(stands(&nut.work.person, &world));
        }
        let read = nut.read(&world);
        println!("{read:?} most {most}");
        let bolt = nut.spanner.nut;
        assert!(read.clicked && (bolt.resists(true).value() / SET - 1.0).abs() < 0.05, "{read:?}");
        assert!((30.0..40.0).contains(&read.pull) && most > SET / WRENCH && most <= 350.0, "{read:?} {most}");
    }
}
