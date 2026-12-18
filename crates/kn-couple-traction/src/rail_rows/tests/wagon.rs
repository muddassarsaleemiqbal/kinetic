//! A test wagon: a 20 t body on two wheelsets 6 m apart, each a 1:20 cone of rolling radius 0.46 m on rail heads
//! 1.5 m apart (`kn_rail`'s RL-03 profiles), on straight track at a grade.

use kn_align::{Piece, Plan, Pose as Place};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};
use kn_rail::creep::{Adhesion, Railhead};
use kn_rail::section::Section;
use kn_rail::table::{ContactTable, Pair};
use kn_rail_network::{Cursor, Edge, EdgeId, Heading, Network};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeters, Radians, RadiansPerMeter};
use libm::{asin, atan, sqrt};

use crate::{Axle, Rails, Wheelset};

pub const BODY: f64 = 20_000.0;
pub const SET: f64 = 1_300.0;
/// A wheelset's polar moment: its two wheels as discs of the rolling radius, the axle's share neglected.
pub const SPIN: f64 = SET * R0 * R0 / 2.0;
pub const R0: f64 = 0.46;
pub const S0: f64 = 0.75;
/// Half the wheelbase.
pub const BASE: f64 = 3.0;
/// The body's centre over the rails' datum.
pub const DECK: f64 = 1.5;
/// Where the wagon's middle starts along the track.
pub const START: f64 = 20.0;
const STEP: f64 = 5e-5;

pub struct Wagon {
    pub world: World,
    pub body: BodyId,
    pub sets: Vec<Wheelset>,
    pub network: Network,
    pub table: ContactTable,
    pub head: Adhesion,
    pub flange: Adhesion,
    pub tangent: DVec3,
    pub lateral: DVec3,
}

fn section(start: (f64, f64, f64), pieces: &[Piece]) -> Section {
    let pose = Place { x: Meters::new(start.0), z: Meters::new(start.1), heading: Radians::new(start.2) };
    Section::new(&Plan::new(pose, pieces).unwrap(), Meters::new(STEP)).unwrap()
}

/// The RL-03 pair: a 1:20 cone 100 mm wide on a rail head with a round top of radius 10 mm (`kn_rail`'s table tests).
pub fn table() -> ContactTable {
    let slope = atan(1.0 / 20.0);
    let cone = section((-0.05, R0 + 0.05 / 20.0, -slope), &[Piece::Line { length: Meters::new(0.1 * sqrt(1.0025)) }]);
    let (r, half) = (0.01, asin(0.8));
    let arc = [Piece::Arc { length: Meters::new(2.0 * r * half), curvature: RadiansPerMeter::new(-1.0 / r) }];
    let origin = Place { x: Meters::new(0.0), z: Meters::new(0.0), heading: Radians::new(half) };
    let at = Plan::new(origin, &arc).unwrap().sample(Meters::new(r * half)).pose;
    let head = section((-at.x.value(), -at.z.value(), half), &arc);
    let pair = Pair {
        wheel: cone,
        rail: head,
        taping: Meters::new(S0),
        rail_at: Meters::new(S0),
        incline: Radians::new(slope),
    };
    ContactTable::new(&pair).unwrap()
}

pub fn body(
    w: &mut World,
    (mass, size): (f64, DVec3),
    inertia: [f64; 3],
    pose: Pose,
    velocity: (DVec3, DVec3),
) -> BodyId {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props);
    desc.velocity = velocity.0;
    desc.angular_velocity = velocity.1;
    let id = w.add_body(&desc).unwrap();
    w.set_group(id, 1);
    id
}

/// The wagon at rest or rolling at `speed` up a track of `grade`, its wheels on the rails of `head`.
pub fn wagon(grade: f64, speed: f64, head: Railhead) -> Wagon {
    on(table(), (0.0, 0.0), grade, speed, head)
}

/// The wagon on `table`'s profiles, shifted `shift` to the track's left (its lateral) and yawed `yaw` towards it (an
/// angle of attack on both wheelsets), at rest or rolling at `speed` up a track of `grade`, its treads on rails of
/// `head` and its flanges on dry gauge faces.
pub fn on(table: ContactTable, place: (f64, f64), grade: f64, speed: f64, head: Railhead) -> Wagon {
    let mut network = Network::new();
    let plan = Plan::new(
        Place { x: Meters::new(0.0), z: Meters::new(0.0), heading: Radians::new(0.0) },
        &[Piece::Line { length: Meters::new(2_000.0) }],
    )
    .unwrap();
    let edge = network.add(Edge::level(plan, Meters::new(0.0), grade, Meters::new(1.435)).unwrap());
    placed(table, (network, edge), place, speed, head)
}

/// The wagon on `table`'s profiles on `network`, its middle at `START` along `edge`, where the track runs straight
/// along the world's `x` (tilted by any grade) for the wagon's length, shifted `shift` and yawed `yaw` as in [`on`].
pub fn placed(
    table: ContactTable,
    (network, edge): (Network, EdgeId),
    (shift, yaw): (f64, f64),
    speed: f64,
    head: Railhead,
) -> Wagon {
    let lift = table.at(Meters::new(shift)).lift.value();
    let f = network.edge(edge).unwrap().frame(Meters::new(START));
    let mut world = World::new(Settings::default());
    let (deck, sets) = add(&mut world, (&network, edge), START, (shift, yaw), (speed, lift));
    let flange = Railhead::FlangeDry.adhesion();
    Wagon {
        world,
        body: deck,
        sets,
        network,
        table,
        head: head.adhesion(),
        flange,
        tangent: DVec3::from(f.tangent),
        lateral: DVec3::from(f.lateral),
    }
}

/// A wagon added to `world`, its middle at `mid` along `edge` of `network`, where the track runs straight for the
/// wagon's length, shifted `shift` to the track's lateral and yawed `yaw` towards it, rolling at `speed` up the track,
/// its wheelsets `lift` over the rails' datum: its deck and its two wheelsets, leading first.
pub fn add(
    world: &mut World,
    (network, edge): (&Network, EdgeId),
    mid: f64,
    (shift, yaw): (f64, f64),
    (speed, lift): (f64, f64),
) -> (BodyId, Vec<Wheelset>) {
    let f = network.edge(edge).unwrap().frame(Meters::new(mid));
    let tangent = DVec3::from(f.tangent);
    let up = DVec3::from(f.up);
    let origin = DVec3::new(f.position[0].value(), f.position[1].value(), f.position[2].value())
        + DVec3::from(f.lateral) * shift;
    let tilt = DQuat::from_rotation_arc(DVec3::X, tangent);
    // Each wheelset is held by the deck yawed towards the track's lateral (`+z`): a turn about its own `−y`.
    let turn = DQuat::from_rotation_y(-yaw);
    let v = tangent * speed;
    let (l, h, w) = (12.0, 2.0, 2.8);
    let inertia = [BODY * (h * h + w * w) / 12.0, BODY * (l * l + w * w) / 12.0, BODY * (l * l + h * h) / 12.0];
    let place = Pose { position: origin + up * DECK, rotation: tilt };
    let deck = body(world, (BODY, DVec3::new(l, h, w)), inertia, place, (v, DVec3::ZERO));
    let mut sets = Vec::new();
    for x in [BASE, -BASE] {
        let at = Pose { position: origin + tangent * x + up * lift, rotation: tilt * turn };
        let side = SET * (3.0 * S0 * S0 + R0 * R0) / 3.0;
        // Rolling forward turns each wheelset back about `+z`, the track's lateral: `ω = −v / r`.
        let spin = tilt * turn * DVec3::Z * (-speed / R0);
        let set = body(world, (SET, DVec3::new(2.0 * R0, 2.0 * R0, 2.0 * S0)), [side, side, SPIN], at, (v, spin));
        let mut hinge =
            JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(x, lift - DECK, 0.0), DVec3::ZERO, DVec3::Z);
        hinge.frame_parent = turn * hinge.frame_parent;
        let joint = world.add_joint(deck, set, &hinge).unwrap();
        let axle = Axle { body: set, hinge: joint, axis: DVec3::Z };
        let cursor = Cursor { edge, station: Meters::new(mid + x), heading: Heading::Up };
        sets.push(Wheelset::new(world, axle, cursor).unwrap());
    }
    (deck, sets)
}

impl Wagon {
    /// One step.
    pub fn step(&mut self) {
        let rails = Rails { network: &self.network, table: &self.table, head: self.head, flange: self.flange };
        for s in &mut self.sets {
            assert!(s.prepare(&mut self.world, &rails));
        }
        self.world.step();
        for s in &mut self.sets {
            s.finish(&self.world);
        }
    }

    /// The body's place along the track.
    pub fn along(&self) -> f64 {
        self.world.pose(self.body).unwrap().position.dot(self.tangent)
    }

    /// The body's speed along the track.
    pub fn speed(&self) -> f64 {
        self.world.velocity(self.body).unwrap().0.dot(self.tangent)
    }

    /// Sets every wheelset's brake.
    pub fn brake(&mut self, torque: f64) {
        for s in &mut self.sets {
            s.set_brake(NewtonMeters::new(torque));
        }
    }

    /// The rails' normal forces on all four wheels together.
    pub fn load(&self) -> f64 {
        self.sets.iter().flat_map(|s| s.loads()).map(|n| n.value()).sum()
    }
}
