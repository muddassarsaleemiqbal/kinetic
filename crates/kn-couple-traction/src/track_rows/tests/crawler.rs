//! A test crawler: a 20 t machine on two tracks 3.6 m long and 0.6 m wide, 2.4 m apart, seven road wheels a track (the
//! prototype of `tracks.md` §4.1), each track driven by a sprocket of 0.35 m pitch radius at its rear.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_track::shoe::Plate;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Radians};

use crate::{Gear, Road, Run, Track};

pub const MASS: f64 = 20_000.0;
pub const SPROCKET: f64 = 300.0;
pub const RADIUS: f64 = 0.35;
pub const RUN: f64 = 3.6;
pub const TREAD: f64 = 2.4;
pub const HEIGHT: f64 = 1.0;
pub const WHEELS: u32 = 7;
/// The shoes' Coulomb coefficient on dry paving: steel, the middle of `tracks.md` §4.2's 0.45–0.55.
pub const FRICTION: f64 = 0.5;

pub struct Crawler {
    pub world: World,
    pub frame: BodyId,
    pub tracks: Vec<Track>,
    pub hubs: Vec<JointId>,
}

pub fn body(w: &mut World, (mass, size): (f64, DVec3), inertia: [f64; 3], pose: Pose) -> BodyId {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let id = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).unwrap();
    w.set_group(id, 1);
    id
}

/// The station points of one track at `z`: the middles of seven equal cells of the run, `HEIGHT` below the frame's
/// centre.
pub fn stations(z: f64) -> Vec<DVec3> {
    let cell = RUN / f64::from(WHEELS);
    (0..WHEELS).map(|i| DVec3::new(-RUN / 2.0 + (f64::from(i) + 0.5) * cell, -HEIGHT, z)).collect()
}

/// The crawler facing `+x` on a slope rising toward `+x` at `slope`, its shoes on the ground.
pub fn crawler(slope: Radians) -> Crawler {
    let mut world = World::new(Settings::default());
    let tilt = DQuat::from_rotation_z(slope.value());
    let place = |local: DVec3| Pose { position: tilt * local, rotation: tilt };
    let m = MASS - 2.0 * SPROCKET;
    let (l, h, w) = (4.0, 1.0, 3.0);
    let inertia = [m * (h * h + w * w) / 12.0, m * (l * l + w * w) / 12.0, m * (l * l + h * h) / 12.0];
    let frame = body(&mut world, (m, DVec3::new(l, h, w)), inertia, place(DVec3::new(0.0, HEIGHT, 0.0)));
    let plate = Plate {
        width: Meters::new(0.6),
        pitch: Meters::new(0.19),
        grouser: Meters::new(0.05),
        rigid_friction: FRICTION,
    };
    let mut tracks = Vec::new();
    let mut hubs = Vec::new();
    for z in [TREAD / 2.0, -TREAD / 2.0] {
        let at = DVec3::new(-RUN / 2.0, RADIUS, z);
        let spin = SPROCKET * RADIUS * RADIUS / 2.0;
        let sprocket = body(&mut world, (SPROCKET, DVec3::new(0.7, 0.7, 0.3)), [spin, spin, spin], place(at));
        let hinge =
            JointDesc::new(JointKind::Hinge { limits: None }, at - DVec3::new(0.0, HEIGHT, 0.0), DVec3::ZERO, DVec3::Z);
        let hub = world.add_joint(frame, sprocket, &hinge).unwrap();
        let gear = Gear { frame, heading: DVec3::X, sprocket, hub, axle: DVec3::Z, radius: Meters::new(RADIUS) };
        let run = Run { stations: stations(z), length: Meters::new(RUN), plate };
        tracks.push(Track::new(&mut world, gear, &run).unwrap());
        hubs.push(hub);
    }
    Crawler { world, frame, tracks, hubs }
}

impl Crawler {
    /// One step on `road`.
    pub fn step(&mut self, road: &impl Road) {
        for t in &mut self.tracks {
            assert!(t.prepare(&mut self.world, road));
        }
        self.world.step();
        for t in &mut self.tracks {
            t.finish(&self.world);
        }
    }

    /// The frame's centre.
    pub fn at(&self) -> DVec3 {
        self.world.pose(self.frame).unwrap().position
    }

    /// Sets each track's travel brake.
    pub fn brake(&mut self, torque: f64) {
        for t in &mut self.tracks {
            t.set_brake(NewtonMeters::new(torque));
        }
    }

    /// Drives each sprocket toward its hinge rate (rad/s) as a stiff hydraulic motor would.
    pub fn drive(&mut self, rates: [f64; 2]) {
        let stiff = 1.0e6;
        for (hub, rate) in self.hubs.clone().into_iter().zip(rates) {
            let drive = Drive::Torque {
                torque: NewtonMeters::new(stiff * rate),
                damping: NewtonMeterSecondsPerRadian::new(stiff),
            };
            self.world.set_joint_drive(hub, drive);
        }
    }
}
