//! A tram that runs through the crowd's town, and people who wait for it (`person-body-balance.md` §5): a 20 t car 12 m
//! long on its rail, up and down a street that crosses the town's walkways at up to 30 km/h. The crowd sees it as a
//! [`Vehicle`]; anyone who does not get out of its way is hit by the body itself. Its windows, its wheels and its
//! grooved rails are drawn and weigh nothing ([`Tram::parts`]).

use kn_math::{DQuat, DVec3};
use kn_person::crowd::Vehicle;
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{KilogramMetersSquared, Kilograms, NewtonSecondsPerMeter, Newtons};

use super::deck::{Trip, trip};
use super::walker::SiteError;
use crate::rig::cylinder;

/// The car's size, m, its mass, kg, and how high it hangs over the street, m.
const SIZE: DVec3 = DVec3::new(12.0, 2.9, 2.4);
const MASS: f64 = 20_000.0;
const OVER: f64 = 0.25;
/// Half its street, m.
const HALF: f64 = 60.0;
/// Its run from end to end: 1.0 m/s² off and 1.2 on its brakes, as a tram's passengers bear standing, 8.3 m/s and 8 s
/// at each end.
const RUN: Trip = Trip { off: 1.0, brake: 1.2, jerk: 1.0, top: 8.3, cruise: 5.7, rest: 8.0 };
/// Its motors' hold on its speed, N·s/m.
const SERVO: f64 = 2.0e6;

/// Its wheels' radius and width, m, and where its axles are from its middle: two bogies of two.
const WHEEL: (f64, f64) = (0.30, 0.12);
const AXLES: [f64; 4] = [-4.7, -2.9, 2.9, 4.7];
/// Half the standard gauge between its rails' middles, m, and a rail's width and height over the street, m.
const GAUGE: f64 = 0.7525;
const RAIL: (f64, f64) = (0.07, 0.012);

/// What a part of the tram that is no body is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TramPart {
    /// A rail in the street.
    Rail,
    /// A window.
    Window,
    /// A wheel.
    Wheel,
    /// The bar across a wheel's face that shows it turn.
    Bar,
}

/// The tram.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Tram {
    /// Its car.
    pub body: BodyId,
    rail: JointId,
}

impl Tram {
    /// A tram at the start of its street along x at `z`.
    ///
    /// # Errors
    ///
    /// A body or a joint the world refuses.
    pub fn new(world: &mut World, z: f64) -> Result<Self, SiteError> {
        let shape = Shape::cuboid(SIZE);
        let paint = Material { friction: 0.4, ..Material::STEEL };
        let mut mass = MassProperties::of(&shape, &paint);
        let scale = MASS / mass.mass.value();
        mass.mass = Kilograms::new(MASS);
        mass.inertia = mass.inertia.map(|i| KilogramMetersSquared::new(i.value() * scale));
        let at = DVec3::new(-HALF, OVER + 0.5 * SIZE.y, z);
        let body =
            world.add_body(&BodyDesc::dynamic(shape, paint, Pose::at(at)).with_mass(mass)).map_err(|_| SiteError)?;
        // Its rail is held in the street.
        let sunk = Pose::at(DVec3::new(-HALF, -0.5, z));
        let street = world
            .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, sunk))
            .map_err(|_| SiteError)?;
        world.ignore_contacts(street, body);
        let mut desc = JointDesc::new(JointKind::Slider { limits: None }, at - sunk.position, DVec3::ZERO, DVec3::X);
        desc.anchor_parent = at - sunk.position;
        let rail = world.add_joint(street, body, &desc).map_err(|_| SiteError)?;
        Ok(Self { body, rail })
    }

    /// Drives it for the step at `t`.
    pub fn drive(&self, world: &mut World, t: f64) {
        let force = Newtons::new(SERVO * trip(t, RUN));
        world.set_joint_drive(self.rail, Drive::Force { force, damping: NewtonSecondsPerMeter::new(SERVO) });
    }

    /// Its parts that are no bodies: the rails, the windows down both its sides and its ends, and the wheels, turned as
    /// far as its way along the rail turns them.
    #[must_use]
    pub fn parts(&self, world: &World) -> Vec<(TramPart, Shape, Pose)> {
        let Some(car) = world.pose(self.body) else { return Vec::new() };
        let mut out = Vec::new();
        let street = |z: f64| Pose::at(DVec3::new(0.0, 0.5 * RAIL.1, car.position.z + z));
        let rail = Shape::cuboid(DVec3::new(2.0 * HALF + SIZE.x, RAIL.1, RAIL.0));
        out.extend([-GAUGE, GAUGE].map(|z| (TramPart::Rail, rail, street(z))));
        let on = |at: DVec3| Pose { position: car.transform_point(at), rotation: car.rotation };
        let pane = Shape::cuboid(DVec3::new(1.5, 1.0, SIZE.z + 0.03));
        let windows = [-4.5, -2.7, -0.9, 0.9, 2.7, 4.5].map(|x| on(DVec3::new(x, 0.45, 0.0)));
        out.extend(windows.map(|p| (TramPart::Window, pane, p)));
        let ends = Shape::cuboid(DVec3::new(SIZE.x + 0.03, 1.1, SIZE.z - 0.5));
        out.push((TramPart::Window, ends, on(DVec3::Y * 0.4)));
        let turn = DQuat::from_rotation_z(-(car.position.x + HALF) / WHEEL.0);
        let across = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let down = WHEEL.0 + RAIL.1 - car.position.y;
        for x in AXLES {
            for side in [-1.0, 1.0] {
                let at = car.position + DVec3::new(x, down, side * GAUGE);
                let wheel = cylinder(WHEEL.0, WHEEL.1);
                out.push((TramPart::Wheel, wheel, Pose::new(at, turn * across)));
                let bar = Shape::cuboid(DVec3::new(1.8 * WHEEL.0, 0.08, WHEEL.1 + 0.02));
                out.push((TramPart::Bar, bar, Pose::new(at, turn)));
            }
        }
        out
    }

    /// It as the crowd sees it.
    #[must_use]
    pub fn seen(&self, world: &World) -> Option<Vehicle> {
        let (pose, velocity) = (world.pose(self.body)?, world.velocity(self.body)?.0);
        Some(Vehicle { position: pose.position, velocity, nose: DVec3::X, half: [0.5 * SIZE.x, 0.5 * SIZE.z] })
    }
}

#[cfg(test)]
mod tests {
    use std::collections::{BTreeMap, BTreeSet};

    use crate::person::PersonKind;

    /// The tram goes down its street through the site's walkways: a hundred workers and the townspeople beyond keep out
    /// of its way, those in whole bodies and those that are points. No one is ever inside its outline, and some did
    /// wait: they came no nearer to its lane while it went by beside them, and crossed it once it had.
    #[test]
    fn a_crowd_lets_a_tram_through() {
        let mut site = PersonKind::Crowd.build(1).unwrap();
        let ground = |_: f64, _: f64| 0.0;
        let (mut nearest, mut held, mut crossed) = (f64::MAX, BTreeMap::new(), BTreeSet::new());
        for step in 0..240 * 45_u32 {
            site.step(&mut crate::person::site::SiteSplit::default());
            if !step.is_multiple_of(60) {
                continue;
            }
            let crowd = site.people().crowd();
            let Some(tram) = crowd.vehicles().first().copied() else { continue };
            for i in 0..u32::try_from(crowd.len()).unwrap() {
                let id = kn_person::crowd::AgentId(i);
                if crowd.lod(id) == Some(kn_person::crowd::Lod::Statistical) {
                    continue;
                }
                let s = crowd.state(id, &ground).unwrap();
                let off = s.position - tram.position;
                let (x, z) = ((off.x.abs() - tram.half[0]).max(0.0), (off.z.abs() - tram.half[1]).max(0.0));
                let d = x.hypot(z);
                nearest = nearest.min(d);
                let side = off.z.signum();
                if x == 0.0 && z < 2.0 && s.velocity.z * side > -0.1 {
                    held.entry(i).or_insert(side);
                }
                if off.z.abs() > tram.half[1] && held.get(&i).is_some_and(|from| *from == -side) {
                    crossed.insert(i);
                }
            }
        }
        println!("nearest {nearest:.2} m, held {held:?}, of whom crossed {crossed:?}");
        assert!(nearest > 0.05 && !crossed.is_empty(), "{nearest} m, held {held:?}, crossed {crossed:?}");
    }
}
