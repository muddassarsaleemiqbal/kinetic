//! Workers with tools in their hands (`person-motion-interaction.md` §3.4; decisions §1215): the person lab's bench 8.
//!
//! - `lever`: one pumps a hydraulic jack under a trailer's corner, one tightens a flange's nut with a torque wrench until it clicks.
//! - `pour`: one fills a machine's tank from a pump whose nozzle shuts itself off.
//! - `spray`: one puts out a burning pan with a powder extinguisher.
//! - `clamps`: one clips jump leads on, in order, and the flat battery's starter turns.
//!
//! Each is a person on their feet and a thing in the world: what the tool resists goes through the hand, the arm, the trunk and the boots into the floor.

mod clamps;
mod drawn;
mod glide;
mod lever;
mod pour;
mod spray;

pub use clamps::{Clamping, Jumped, Jumper};
pub use drawn::ToolPart;
pub use lever::{Jacked, Jacking, Tightened, Tightening, Work};
pub use pour::{Filled, Filler, Filling};
pub use spray::{Doused, Douser};

use kn_couple_person::Person;
use kn_math::{DQuat, DVec3};
use kn_person::body::{Build, Layout};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};

use super::walker::SiteError;
use crate::save::part::{read, write};

/// When a worker starts, s.
const STARTS: f64 = 1.0;

/// The workers.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
pub struct Tools {
    /// At the jack.
    pub jack: Jacking,
    /// At the flange.
    pub nut: Tightening,
    /// At the pump.
    pub filler: Filler,
    /// At the fire.
    pub douser: Douser,
    /// At the two batteries.
    pub jumper: Jumper,
}

/// How far apart they stand, m.
const APART: f64 = 3.0;

impl Tools {
    /// The workers on a level floor round `at`, in collision groups from `group`.
    ///
    /// # Errors
    ///
    /// A body or joint the world refuses.
    pub fn new(world: &mut World, at: DVec3, mut group: impl FnMut() -> u32) -> Result<Self, SiteError> {
        Ok(Self {
            jack: Jacking::new(world, at, group())?,
            nut: Tightening::new(world, at + DVec3::Z * APART, group())?,
            filler: Filler::new(world, at + DVec3::Z * (2.0 * APART), group())?,
            douser: Douser::new(world, at - DVec3::Z * (2.0 * APART), group())?,
            jumper: Jumper::new(world, at - DVec3::Z * APART, group())?,
        })
    }

    /// Their save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        write(&(self, self.jumper.save()?), "the ones with tools")
    }

    /// Reads [`Tools::save`]'s bytes back.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save.
    pub fn load(bytes: &[u8]) -> Result<Self, String> {
        let (mut own, circuit): (Self, Option<Vec<u8>>) = read(bytes, "the ones with tools")?;
        own.jumper.load(circuit.as_deref())?;
        Ok(own)
    }

    /// The people.
    pub fn people(&self) -> impl Iterator<Item = &Person> {
        [&self.jack.work.person, &self.nut.work.person, &self.filler.person, &self.douser.person, &self.jumper.person]
            .into_iter()
    }

    /// What of the tools no body shows, to draw.
    #[must_use]
    pub fn parts(&self, world: &World) -> Vec<(ToolPart, Shape, Pose)> {
        let mut out = self.filler.parts(world);
        out.extend(self.douser.parts(world));
        out.extend(self.jumper.parts(world));
        out
    }

    /// Before the world's step.
    pub fn control(&mut self, world: &mut World) {
        self.jack.control(world);
        self.nut.control(world);
        self.filler.control(world);
        self.douser.control(world);
        self.jumper.control(world);
    }
}

fn person(world: &mut World, at: DVec3, group: u32) -> Result<Person, SiteError> {
    Person::spawn(world, Layout::standing(Build::REFERENCE), Pose::at(at), DVec3::Y, group).map_err(|_| SiteError)
}

/// A box fixed to the ground.
fn fixed(world: &mut World, size: DVec3, at: DVec3, group: u32) -> Result<BodyId, SiteError> {
    let body =
        world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at))).map_err(|_| SiteError)?;
    world.set_group(body, group);
    Ok(body)
}

/// A trough of two boards under a rod of `radius` that is kept at `at`, along x: it lies there until a hand takes it.
fn rest(world: &mut World, at: DVec3, radius: f64) -> Result<(), SiteError> {
    for side in [-1.0, 1.0] {
        let board = DVec3::new(0.12, 0.01, 0.05);
        let tilt = DQuat::from_rotation_x(side * core::f64::consts::FRAC_PI_4);
        let out = tilt * DVec3::NEG_Y * (radius + 0.5 * board.y);
        let body = BodyDesc::fixed(Shape::cuboid(board), Material::RUBBER, Pose::new(at + out, tilt));
        world.add_body(&body).map_err(|_| SiteError)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One of the workers on a floor of their own.
    pub(super) fn alone<T>(build: impl FnOnce(&mut World, DVec3, u32) -> Result<T, SiteError>) -> (World, T) {
        let mut world = World::new(kn_physics::Settings::default());
        let floor = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
        let concrete = Material { friction: 0.7, ..Material::CONCRETE };
        world.add_body(&BodyDesc::fixed(floor, concrete, Pose::at(DVec3::Y * -0.5))).unwrap();
        let worker = build(&mut world, DVec3::ZERO, 1).unwrap();
        (world, worker)
    }

    /// Whether they are on their feet: the centre of mass 0.8 m and more over the ankles, and within a step of them.
    pub(super) fn stands(person: &Person, world: &World) -> bool {
        let off = person.centre_of_mass(world).0 - person.ankles(world).unwrap();
        let up = off.y > 0.75 && off.with_y(0.0).length() < 0.25;
        if !up {
            println!("the centre of mass is {off:.3} from the ankles");
        }
        up
    }

    /// Saved four seconds in, every hand at a tool, all go on bit for bit; and their hoses, leads and flames are there to be drawn.
    #[test]
    fn they_go_on_bit_for_bit_from_a_save() {
        let bench = || crate::person::PersonBench::Tools.build(false).unwrap();
        let r = crate::save::go_on(bench(), bench(), 240, 60).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        let mut site = bench();
        let _ = site.frame();
        let parts = site.tools().unwrap().parts(site.world());
        for part in [ToolPart::Hose, ToolPart::Red, ToolPart::Black, ToolPart::Flame] {
            assert!(parts.iter().any(|(p, ..)| *p == part), "{part:?}");
        }
    }
}
