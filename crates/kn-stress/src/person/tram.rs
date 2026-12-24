//! A tram that runs through the crowd's town, and people who wait for it (`person-body-balance.md` §5): a 20 t car 12 m
//! long on its rail, up and down a street that crosses the town's walkways at up to 30 km/h. The crowd sees it as a
//! [`Vehicle`]; anyone who does not get out of its way is hit by the body itself.

use kn_math::DVec3;
use kn_person::crowd::Vehicle;
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{KilogramMetersSquared, Kilograms, NewtonSecondsPerMeter, Newtons};

use super::deck::{Trip, trip};
use super::walker::SiteError;

/// The car's size, m, its mass, kg, and how high it hangs over the street, m.
const SIZE: DVec3 = DVec3::new(12.0, 2.9, 2.4);
const MASS: f64 = 20_000.0;
const OVER: f64 = 0.25;
/// Half its street, m.
const HALF: f64 = 180.0;
/// Its run from end to end: 1.0 m/s² off and 1.2 on its brakes, as a tram's passengers bear standing, 8.3 m/s and 8 s
/// at each end.
const RUN: Trip = Trip { off: 1.0, brake: 1.2, jerk: 1.0, top: 8.3, cruise: 34.0, rest: 8.0 };
/// Its motors' hold on its speed, N·s/m.
const SERVO: f64 = 2.0e6;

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

    /// It as the crowd sees it.
    #[must_use]
    pub fn seen(&self, world: &World) -> Option<Vehicle> {
        let (pose, velocity) = (world.pose(self.body)?, world.velocity(self.body)?.0);
        Some(Vehicle { position: pose.position, velocity, nose: DVec3::X, half: [0.5 * SIZE.x, 0.5 * SIZE.z] })
    }
}

#[cfg(test)]
mod tests {
    use crate::person::PersonKind;

    /// The tram goes down its street through the site's walkways: a hundred workers and the townspeople beyond keep out
    /// of its way, those in whole bodies and those that are points. No one is ever inside its outline, and some did
    /// wait: they stood within two metres of its lane while it went by.
    #[test]
    fn a_crowd_lets_a_tram_through() {
        let mut site = PersonKind::Crowd.build(1).unwrap();
        let ground = |_: f64, _: f64| 0.0;
        let (mut nearest, mut waited) = (f64::MAX, 0_usize);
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
                waited += usize::from(x == 0.0 && z < 2.0 && s.velocity.length() < 0.4);
            }
        }
        println!("nearest {nearest:.2} m, waited {waited}");
        assert!(nearest > 0.05 && waited > 0, "{nearest} m, {waited}");
    }
}
