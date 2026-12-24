//! Three workers who each reach over a tractor's drive shaft for the straw that hangs on it (`machines-drivetrain.md`
//! §5.3, ISO 5673-1 and its guard, ISO 5674): the first shaft runs in a guard on its own bearings that a chain holds
//! still; the second's chain is off and its bearings have seized, so that the guard turns with the shaft; the third is
//! bare.
//!
//! The shafts turn at 540 rpm in their bearings, a tractor's torque behind them. What a sleeve does on one is
//! `kn_couple_person::snag`'s.

use kn_couple_person::Person;
use kn_couple_person::snag::{Clothes, Turning};
use kn_math::{DQuat, DVec3};
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Layout};
use kn_person::interact::reach::Grip;
use kn_physics::{
    BodyDesc, BodyId, Drive, ExternalKind, ExternalRowId, JointDesc, JointFriction, JointId, JointKind, Material, Pose,
    RowSide, Shape, World,
};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Radians};

use super::cab::solid;
use super::walker::SiteError;
use crate::rig::cylinder;

/// The shaft's turning, rad/s, and how hard the tractor holds it there, N·m·s/rad: 1.7 kN·m from a stand, 95 kW's.
const TURNS: f64 = 540.0 * core::f64::consts::TAU / 60.0;
const HOLDS: f64 = 30.0;
/// The shaft's and its guard's radius, their length and their mass, m and kg.
const SHAFT: (f64, f64, f64) = (0.033, 1.1, 9.0);
const GUARD: (f64, f64, f64) = (0.055, 0.9, 1.6);
/// What the guard's nylon bearings drag it round with, whole and seized, and what its chain holds, N·m (estimates).
const DRAGS: [f64; 2] = [0.5, 80.0];
const CHAIN: f64 = 300.0;
/// The shaft ahead of the ankles and over the floor, m, and the hand past it and over it where it reaches for the
/// straw.
const AT: (f64, f64) = (0.28, 0.92);
const OVER: (f64, f64) = (0.12, 0.07);
/// When the first reaches out, s, and how much later each next one; and the trunk's lean at most, rad.
const FIRST: f64 = 1.0;
const NEXT: f64 = 1.0;
/// How long the hand takes to come up before the shaft, s, and where it is then, from the shaft: above it, not through
/// it.
const RISES: f64 = 1.0;
const BEFORE: (f64, f64) = (-0.06, 0.24);
const LEAN: f64 = 0.4;
/// How far a pelvis may be from over the ankles, m, before that is a fall.
const TIPS: f64 = 0.25;

/// What is over a shaft.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Cover {
    /// A guard whose chain holds it still.
    Chained,
    /// A guard whose chain is off and whose bearings have seized.
    Seized,
    /// Nothing.
    Bare,
}

/// What a worker's instruments show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reached {
    /// What is over the shaft.
    pub cover: Cover,
    /// The turning of what they reach over, rpm.
    pub turns: f64,
    /// How many limbs' clothing is caught, and how many have had it torn off.
    pub clothes: [usize; 2],
    /// The hardest it was pulled, N.
    pub most: f64,
    /// Whether they are off their feet.
    pub fallen: bool,
}

/// A worker before a shaft.
#[derive(serde::Serialize, serde::Deserialize)]
struct Stand {
    cover: Cover,
    person: Person,
    clothes: Clothes,
    /// The shaft and, before it, its guard.
    parts: Vec<Turning>,
    drive: JointId,
    drag: Option<ExternalRowId>,
    reach: DVec3,
}

/// The three.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Shafts {
    stands: Vec<Stand>,
    time: f64,
    /// Whether the tractors still run.
    on: bool,
}

/// A round part of `(radius, length, mass)` across at `at`, turning on `base` with `friction` in its bearing.
fn turning(
    world: &mut World,
    base: (BodyId, DVec3),
    (radius, length, mass): (f64, f64, f64),
    (material, friction): (Material, f64),
) -> Result<(Turning, JointId), SiteError> {
    let (base, at) = base;
    let across = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let desc = BodyDesc::dynamic(cylinder(radius, length), material, Pose::new(at, across))
        .with_mass(solid(mass, DVec3::new(length, 2.0 * radius, 2.0 * radius)));
    let body = world.add_body(&desc).map_err(|_| SiteError)?;
    world.ignore_contacts(base, body);
    let inside = world.pose(base).ok_or(SiteError)?.inverse().transform_point(at);
    let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, inside, DVec3::ZERO, DVec3::Z);
    hinge.frame_child = across.inverse() * hinge.frame_parent;
    hinge.friction = JointFriction { torque: NewtonMeters::new(friction), force: Newtons::new(0.0) };
    let joint = world.add_joint(base, body, &hinge).map_err(|_| SiteError)?;
    let (radius, half) = (Meters::new(radius), Meters::new(0.5 * length));
    Ok((Turning { body, centre: DVec3::ZERO, axis: DVec3::X, radius, half }, joint))
}

/// A lug of `size` on the side of a round part, `along` from its middle: the shaft's yoke, the eye for the guard's
/// chain. It is what shows that the part turns.
fn lug(world: &mut World, part: &Turning, along: f64, size: DVec3) -> Result<(), SiteError> {
    let pose = world.pose(part.body).ok_or(SiteError)?;
    let at = DVec3::new(along, part.radius.value() + 0.4 * size.y, 0.0);
    let desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, pose.compose(&Pose::at(at)));
    let body = world.add_body(&desc).map_err(|_| SiteError)?;
    let held = JointDesc::new(JointKind::Fixed, at, DVec3::ZERO, DVec3::X);
    world.add_joint(part.body, body, &held).map_err(|_| SiteError)?;
    Ok(())
}

impl Shafts {
    /// The three on level concrete round `at`, 2.5 m apart, in collision groups from `group`.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(world: &mut World, at: DVec3, mut group: impl FnMut() -> u32) -> Result<Self, SiteError> {
        let mut stands = Vec::new();
        for (n, cover) in (0_u32..).zip([Cover::Chained, Cover::Seized, Cover::Bare]) {
            let foot = at + DVec3::Z * (2.5 * (f64::from(n) - 1.0));
            stands.push(Stand::new(world, foot, cover, group())?);
        }
        Ok(Self { stands, time: 0.0, on: true })
    }

    /// The people.
    pub fn people(&self) -> impl Iterator<Item = &Person> {
        self.stands.iter().map(|s| &s.person)
    }

    /// Their instruments.
    #[must_use]
    pub fn read(&self, world: &World) -> Vec<Reached> {
        self.stands.iter().map(|s| s.read(world)).collect()
    }

    /// The cloth that a shaft has hold of: each strip's ends, on the shaft and on the limb.
    #[must_use]
    pub fn strips(&self, world: &World) -> Vec<[DVec3; 2]> {
        let caught = self.stands.iter().flat_map(|s| s.clothes.strips());
        caught.filter_map(|rope| world.rope_span(rope, 0)).map(|(a, b)| [a, b]).collect()
    }

    /// Stops the tractors.
    pub const fn switch_off(&mut self) {
        self.on = false;
    }

    /// Before the world's step: the shafts, the clothes and each body's drives.
    pub fn control(&mut self, world: &mut World) {
        let mut from = FIRST;
        for s in &mut self.stands {
            s.control(world, self.on, self.time - from);
            from += NEXT;
        }
        self.time += world.settings().step.value();
    }
}

impl Stand {
    /// A worker standing at `foot`, a shaft before them with `cover` over it, in collision group `group`.
    fn new(world: &mut World, foot: DVec3, cover: Cover, group: u32) -> Result<Self, SiteError> {
        let person = Person::spawn(world, Layout::standing(Build::REFERENCE), Pose::at(foot), DVec3::Y, group)
            .map_err(|_| SiteError)?;
        let ankles = person.ankles(world).ok_or(SiteError)?;
        let at = DVec3::new(ankles.x + AT.0, foot.y + AT.1, foot.z);
        let mut posts = [-0.65, 0.65].map(|z| {
            let size = DVec3::new(0.10, AT.1 + 0.06, 0.08);
            let place = Pose::at(DVec3::new(at.x, foot.y + 0.5 * size.y, at.z + z));
            world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, place)).map_err(|_| SiteError)
        });
        let base = core::mem::replace(&mut posts[0], Err(SiteError))?;
        let far = core::mem::replace(&mut posts[1], Err(SiteError))?;
        let (shaft, drive) = turning(world, (base, at), SHAFT, (Material::STEEL, 1.0))?;
        world.ignore_contacts(far, shaft.body);
        lug(world, &shaft, -0.50, DVec3::new(0.05, 0.03, 0.03))?;
        let (mut parts, mut drag) = (Vec::new(), None);
        if cover != Cover::Bare {
            let (hold, drags) = if cover == Cover::Chained { (CHAIN, DRAGS[0]) } else { (0.0, DRAGS[1]) };
            let (guard, joint) = turning(world, (base, at), GUARD, (Material::RUBBER, hold))?;
            world.ignore_contacts(guard.body, shaft.body);
            lug(world, &guard, -0.40, DVec3::new(0.02, 0.03, 0.01))?;
            let sides = [RowSide::Joint { joint, j: DVec3::X }, RowSide::Joint { joint: drive, j: DVec3::NEG_X }];
            let kind = ExternalKind::Bounded { cap: drags, slope: 0.0, rate: 0.0 };
            drag = Some(world.add_external_row(&sides, kind).map_err(|_| SiteError)?);
            parts.push(guard);
        }
        parts.push(shaft);
        let reach = at + DVec3::new(OVER.0, OVER.1, 0.18);
        Ok(Self { cover, person, clothes: Clothes::default(), parts, drive, drag, reach })
    }

    /// Whether the body is no longer over its feet.
    fn fallen(&self, world: &World) -> bool {
        let (Some(pelvis), Some(ankles)) = (self.person.pelvis(world), self.person.ankles(world)) else { return true };
        let off = pelvis - ankles;
        off.with_y(0.0).length() > TIPS || off.y < 0.5
    }

    fn read(&self, world: &World) -> Reached {
        let turns = self.parts.first().map_or(0.0, |p| p.rate(world).value());
        Reached {
            cover: self.cover,
            turns: turns.abs() * 60.0 / core::f64::consts::TAU,
            clothes: self.clothes.count(),
            most: self.clothes.most().value(),
            fallen: self.fallen(world),
        }
    }

    /// One worker's step, `since` seconds past when they reach out for the straw, until something has them by the
    /// sleeve.
    fn control(&mut self, world: &mut World, on: bool, since: f64) {
        // Off, the shaft runs down in its bearings.
        let (torque, damping) = if on { (HOLDS * TURNS, HOLDS) } else { (0.0, 0.0) };
        let (torque, damping) = (NewtonMeters::new(torque), NewtonMeterSecondsPerRadian::new(damping));
        world.set_joint_drive(self.drive, Drive::Torque { torque, damping });
        self.clothes.step(world, &self.person, &self.parts, world.settings().step);
        let mut posture = self.person.balance_posture(world, DVec3::X);
        if since >= 0.0 && self.clothes.count() == [0, 0] && !self.person.is_out() {
            let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
            let up = self.reach + DVec3::new(BEFORE.0 - OVER.0, BEFORE.1 - OVER.1, 0.0);
            let point = if since < RISES { up } else { self.reach };
            let grip = Grip { point, hand };
            let _ = self.person.free_reach_posture(world, Side::Right, &grip, Radians::new(LEAN), &mut posture);
        }
        self.person.hold(world, &posture);
    }
}

#[cfg(test)]
mod tests {
    use crate::person::PersonBench;

    /// All three reach over at the same height. The chained guard stands still and nothing happens. The seized guard
    /// and the bare shaft each take the sleeve within a turn of its lying on them, and pull until it tears at 2 kN: a
    /// sleeve a hand's breadth round a bare shaft of 33 mm asks 70 N·m of a tractor that has 1,700. The tractors
    /// stopped, the shafts run down.
    #[test]
    fn a_guard_that_stands_still_is_what_saves_a_sleeve() {
        let mut site = PersonBench::Shock.build(false).unwrap();
        let read = |site: &crate::person::Site| site.shafts().unwrap().read(site.world());
        let mut caught = [None; 3];
        for frame in 0..60 * 8 {
            let _ = site.frame();
            for (c, r) in caught.iter_mut().zip(read(&site)) {
                *c = c.or((r.clothes != [0, 0]).then_some(f64::from(frame) / 60.0));
            }
        }
        let r = read(&site);
        println!("caught at {caught:.2?} s: {r:.1?}");
        assert!(r[0].turns < 1.0 && r[0].clothes == [0, 0] && !r[0].fallen);
        for (k, turned) in r.iter().enumerate().skip(1) {
            assert!(turned.turns > 500.0 && turned.clothes[1] == 1 && turned.most > 2_000.0, "{turned:?}");
            assert!(caught[k].is_some_and(|t| t < 5.0));
        }
        site.switch_off();
        for _ in 0..60 * 5 {
            let _ = site.frame();
        }
        assert!(read(&site)[2].turns < 500.0);
    }
}
