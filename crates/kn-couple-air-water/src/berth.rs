//! A boat alongside (`docs/catalogue/marine.md`, `mooring_fitting`): the fenders that take her way off, the lines that hold her there, and the
//! cleats that pass their pull into her deck.
//!
//! **The fender** is a cylinder of thin PVC blown up with air, which bends freely and does not stretch. Squeezed by `δ` between her side and
//! the quay its round flattens to a stadium of the same girth, `w = π δ / 2` flat on either side, over which its air presses, `F = p w L`. Its
//! air has no time to give its heat away, so its pressure goes by its volume to the 1.4. It is soft at first and hard at last, and takes `∫ F dδ` of
//! the boat's way before the plates meet.
//!
//! **The line** is three-strand nylon, 20 % longer at half its strength (Marlow Ropes' data sheet for 3 Strand Nylon, MA-DA-115, which has 12 mm
//! part at 29.4 kN), and stiffer the more it is stretched: `T = T_b (ε / 0.283)²`, a parabola through that point, this project's. It pulls and
//! never pushes, and it parts at its strength.
//!
//! **The cleat** tears out of the deck where the line's pull on its bolts passes what the deck under them bears.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, Burden};
use kn_units::{Meters, Newtons, Pascals};

/// Standard air, Pa, and its exponent.
const AIR: (f64, f64) = (101_325.0, 1.4);
/// The strain that a nylon line's parabola meets its strength at.
const REACH: f64 = 0.282_842_71;
/// The share of a squeeze's work that the fender's skin and the line's strands keep, as a damping over its stiffness, s (estimate).
const KEEPS: f64 = 0.03;

/// An air-filled fender hung over a boat's side.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fender {
    /// Where its middle hangs, off the boat's centre of mass, her axes.
    pub at: DVec3,
    /// Its diameter and its length.
    pub size: [Meters; 2],
    /// The pressure it is blown up to, over the air's.
    pub blown: Pascals,
}

impl Fender {
    /// What it pushes back with, squeezed by `by`, and how much stiffer it is for each metre more, N/m.
    #[must_use]
    pub fn pushes(&self, by: Meters) -> (Newtons, f64) {
        let force = |by: f64| {
            let [round, long] = self.size.map(Meters::value);
            let by = det::clamp(by, 0.0, 0.98 * round);
            let (flat, thick) = (core::f64::consts::FRAC_PI_2 * by, round - by);
            let whole = core::f64::consts::FRAC_PI_4 * round * round;
            let left = flat * thick + core::f64::consts::FRAC_PI_4 * thick * thick;
            let held = (AIR.0 + self.blown.value()) * det::pow(whole / left, AIR.1) - AIR.0;
            held * flat * long
        };
        let nudge = 1e-4;
        let now = force(by.value());
        (Newtons::new(now), det::max((force(by.value() + nudge) - now) / nudge, 0.0))
    }

    /// Puts its push on `boat` in `world` for the coming step, against a wall through `wall` that faces along `faces`; how far it is squeezed.
    pub fn press(&self, world: &mut impl Burden, boat: BodyId, (wall, faces): (DVec3, DVec3)) -> Meters {
        let (Some(pose), Some((v, w))) = (world.pose(boat), world.velocity(boat)) else { return Meters::ZERO };
        // Its outer side, hung against her own.
        let at = pose.transform_point(self.at);
        let by = self.size[0].value() - (at - wall).dot(faces);
        if by <= 0.0 {
            return Meters::ZERO;
        }
        let (force, stiff) = self.pushes(Meters::new(by));
        let closes = -(v + w.cross(at - pose.position)).dot(faces);
        let push = det::max(force.value() + KEEPS * stiff * closes, 0.0);
        world.apply_force(boat, faces * push, at);
        Meters::new(by)
    }
}

/// A line from a cleat on a boat to a bollard.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Line {
    /// Its cleat, off the boat's centre of mass, her axes, and the bollard, in the world.
    pub ends: [DVec3; 2],
    /// Its length unstretched.
    pub length: Meters,
    /// What it parts at, and what the deck holds its cleat with.
    pub holds: [Newtons; 2],
    /// Whether it still holds, and how it went.
    pub state: Held,
}

/// How a line is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Held {
    /// Whole.
    #[default]
    Whole,
    /// It has parted.
    Parted,
    /// Its cleat is out of the deck.
    TornOut,
}

impl Line {
    /// Its pull, stretched to `long` between its ends.
    #[must_use]
    pub fn pulls(&self, long: Meters) -> Newtons {
        let strain = det::max(long.value() / self.length.value() - 1.0, 0.0) / REACH;
        Newtons::new(self.holds[0].value() * strain * strain)
    }

    /// Puts its pull on `boat` in `world` for the coming step, and parts or tears out its cleat where that is too much; the pull.
    pub fn haul(&mut self, world: &mut impl Burden, boat: BodyId) -> Newtons {
        let (Some(pose), Some((v, w))) = (world.pose(boat), world.velocity(boat)) else { return Newtons::ZERO };
        if self.state != Held::Whole {
            return Newtons::ZERO;
        }
        let cleat = pose.transform_point(self.ends[0]);
        let way = self.ends[1] - cleat;
        let long = way.length();
        let pull = self.pulls(Meters::new(long)).value();
        if pull <= 0.0 {
            return Newtons::ZERO;
        }
        let along = way / long;
        let stiff = 2.0 * det::sqrt(pull * self.holds[0].value()) / (REACH * self.length.value());
        let pays = -(v + w.cross(cleat - pose.position)).dot(along);
        let pull = det::max(pull + KEEPS * stiff * pays, 0.0);
        let [parts, tears] = self.holds.map(Newtons::value);
        if pull >= det::min(parts, tears) {
            self.state = if parts <= tears { Held::Parted } else { Held::TornOut };
        }
        world.apply_force(boat, along * pull, cleat);
        Newtons::new(pull)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

    fn fender() -> Fender {
        Fender { at: DVec3::ZERO, size: [0.3, 1.0].map(Meters::new), blown: Pascals::new(1.5e4) }
    }

    /// Half squeezed, by hand: 0.2356 m flat and 0.15 m thick, 0.0530 m² of its 0.0707, so 116.3 kPa becomes 174.1 and it pushes with 72.8 kPa
    /// over 0.2356 m²: 17.1 kN.
    #[test]
    fn it_pushes_by_its_air_over_its_flat() {
        let (force, stiff) = fender().pushes(Meters::new(0.15));
        assert!((force.value() / 17.14e3 - 1.0).abs() < 5e-3, "{force:?}");
        assert!(stiff > 1.5 * force.value() / 0.15);
    }

    /// 3.6 t coming on at 0.3 m/s has 162 J: the fender is squeezed to where `∫ F dδ` is as much, less what its skin keeps, and sends her off again
    /// slower than she came.
    #[test]
    fn it_stops_a_boat_by_what_it_takes() {
        let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(2.0)), Material::WOOD, Pose::at(DVec3::Z * 0.5));
        desc.velocity = DVec3::NEG_Z * 0.3;
        let boat = world.add_body(&desc).unwrap();
        let mass = world.mass(boat).unwrap().mass.value();
        let mut most = 0.0_f64;
        for _ in 0..1_200 {
            most = most.max(fender().press(&mut world, boat, (DVec3::ZERO, DVec3::Z)).value());
            world.step();
        }
        let sum: f64 =
            (0..1_000).map(|i| fender().pushes(Meters::new(most * (f64::from(i) + 0.5) / 1e3)).0.value()).sum();
        let took = sum * most / 1e3;
        let had = 0.5 * mass * 0.09;
        let leaves = world.velocity(boat).unwrap().0.z;
        println!("{most} m, {took} J of {had}, off at {leaves}");
        assert!((0.8..1.0).contains(&(took / had)) && (0.15..0.28).contains(&leaves));
    }

    /// Ten metres of 12 mm nylon two metres longer pulls 14.7 kN, half its strength, and one metre longer a quarter of that. A cleat that holds 6 kN
    /// is out of the deck before the line parts.
    #[test]
    fn a_line_stretches_and_its_cleat_tears_out_first() {
        let line = Line {
            ends: [DVec3::ZERO, DVec3::X * 10.0],
            length: Meters::new(10.0),
            holds: [2.94e4, 6e3].map(Newtons::new),
            state: Held::Whole,
        };
        for (long, pull) in [(12.0, 14.7e3), (11.0, 3.675e3), (9.0, 0.0)] {
            assert!((line.pulls(Meters::new(long)).value() - pull).abs() < 1.0);
        }
        let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(2.0)), Material::WOOD, Pose::at(DVec3::ZERO));
        desc.velocity = DVec3::NEG_X * 2.0;
        let boat = world.add_body(&desc).unwrap();
        let mut slow = line;
        for _ in 0..480 {
            let _ = slow.haul(&mut world, boat);
            world.step();
        }
        assert_eq!(slow.state, Held::TornOut);
    }
}
