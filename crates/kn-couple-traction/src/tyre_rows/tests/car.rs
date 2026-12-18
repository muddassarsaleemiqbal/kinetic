//! A test sedan: a 1500 kg body on four sprung corners, each a knuckle on a vertical slider and a 205/55 R16 91V tyre
//! on a hinge. Gillespie's ride rates: each corner 1.2 Hz on its quarter mass, damped at 0.3 of critical
//! (*Fundamentals of Vehicle Dynamics*, SAE, 1992, ch. 5: passenger cars ride at 1–1.5 Hz, damped at 0.2–0.4).

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_tyre::size::{Designation, Generated};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonSecondsPerMeter, NewtonsPerMeter, Radians};

use crate::{Road, Tyre};

pub const MASS: f64 = 1500.0;
pub const WHEELBASE: f64 = 2.7;
pub const TRACK: f64 = 1.55;
pub const CG: f64 = 0.55;
pub const WHEEL: f64 = 20.0;
pub const KNUCKLE: f64 = 5.0;

pub struct Car {
    pub world: World,
    pub body: BodyId,
    pub tyres: Vec<Tyre>,

    pub hubs: Vec<JointId>,
}

fn body(w: &mut World, (mass, size): (f64, DVec3), inertia: [f64; 3], pose: Pose, motion: [DVec3; 2]) -> BodyId {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let desc = BodyDesc {
        velocity: motion[0],
        angular_velocity: motion[1],
        ..BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)
    };
    let id = w.add_body(&desc).unwrap();
    w.set_group(id, 1);
    id
}

/// The sedan, facing `+x` up a slope rising toward `+x` at `slope`, its tyres at their free radius on the road.
pub fn sedan(slope: Radians) -> Car {
    sedan_at(slope, 0.0)
}

/// The sedan as [`sedan`], moving forward at `speed` m/s with its wheels rolling at their free radius.
pub fn sedan_at(slope: Radians, speed: f64) -> Car {
    build(slope, speed, Layout { front: 0.5, steer: 0.0, camber: 0.0 })
}

/// Where the sedan's weight sits and how its front wheels are set.
#[derive(Clone, Copy, Debug)]
pub struct Layout {
    /// The share of the weight on the front axle: the body moves forward to put it there.
    pub front: f64,
    /// The front wheels' steer, radians to the left (about `+y`), both the same (parallel steer).
    pub steer: f64,
    /// Every wheel's static camber, radians, its top leaning outward (about the heading).
    pub camber: f64,
}

/// The sedan laid out as `layout`, each corner sprung for 1.2 Hz on the weight it carries.
pub fn build(slope: Radians, speed: f64, layout: Layout) -> Car {
    let mut world = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let r0 = size.free.value();
    let tilt = DQuat::from_rotation_z(slope.value());
    let place = |local: DVec3| Pose { position: tilt * local, rotation: tilt };
    let sprung = MASS - 4.0 * (WHEEL + KNUCKLE);
    let (l, hgt, wd) = (4.5, 0.6, 1.7);
    let box_inertia =
        [sprung * (hgt * hgt + wd * wd) / 12.0, sprung * (l * l + wd * wd) / 12.0, sprung * (l * l + hgt * hgt) / 12.0];
    let ahead = [tilt * DVec3::X * speed, DVec3::ZERO];
    // The whole car's centre `(front − 1/2) L` ahead of the wheelbase's middle; the wheels and knuckles sit
    // symmetrically, so the body carries all of that moment.
    let forward = (layout.front - 0.5) * WHEELBASE * MASS / sprung;
    let chassis =
        body(&mut world, (sprung, DVec3::new(l, hgt, wd)), box_inertia, place(DVec3::new(forward, CG, 0.0)), ahead);
    let omega = 2.0 * core::f64::consts::PI * 1.2;
    let mut tyres = Vec::new();
    let mut hubs = Vec::new();
    for (x, z) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        let share = if x > 0.0 { layout.front } else { 1.0 - layout.front };
        let corner = MASS * share / 2.0;
        let k = corner * omega * omega;
        let spring = Compliance {
            linear_stiffness: NewtonsPerMeter::new(k),
            linear_damping: NewtonSecondsPerMeter::new(2.0 * 0.3 * libm::sqrt(k * corner)),
            ..Compliance::default()
        };
        let turn = if x > 0.0 { DQuat::from_rotation_y(layout.steer) } else { DQuat::IDENTITY };
        // The top toward `+z` on the right, `−z` on the left: about the heading by `±camber`.
        let steer = turn * DQuat::from_rotation_x(z * layout.camber);
        let hub = DVec3::new(x * WHEELBASE / 2.0, r0, z * TRACK / 2.0);
        let turned = Pose { position: tilt * hub, rotation: tilt * steer };
        let rolling = [ahead[0], tilt * steer * DVec3::Z * (-speed / r0)];
        let knuckle = body(&mut world, (KNUCKLE, DVec3::splat(0.2)), [0.05; 3], turned, ahead);
        let wheel = body(&mut world, (WHEEL, DVec3::new(0.6, 0.6, 0.2)), [0.6, 0.6, 1.0], turned, rolling);
        let slide = JointKind::Slider { limits: Some([Meters::new(-0.3), Meters::new(0.3)]) };
        let mut joint =
            JointDesc::new(slide, hub - DVec3::new(forward, CG, 0.0), DVec3::ZERO, DVec3::Y).with_compliance(spring);
        // The knuckle stands turned by the steer and camber in the body: its own frame turned back by them.
        joint.frame_child = steer.inverse() * joint.frame_child;
        world.add_joint(chassis, knuckle, &joint).unwrap();
        let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
        let joint: JointId = world.add_joint(knuckle, wheel, &hinge).unwrap();
        hubs.push(joint);
        tyres.push(Tyre::new(&mut world, (wheel, joint), DVec3::Z, size, size.placard).unwrap());
    }
    Car { world, body: chassis, tyres, hubs }
}

impl Car {
    /// One step on `road`.
    pub fn step(&mut self, road: &impl Road) {
        for t in &mut self.tyres {
            assert!(t.prepare(&mut self.world, road));
        }
        self.world.step();
        for t in &mut self.tyres {
            t.finish(&self.world);
        }
    }

    /// The body's centre.
    pub fn at(&self) -> DVec3 {
        self.world.pose(self.body).unwrap().position
    }
}
