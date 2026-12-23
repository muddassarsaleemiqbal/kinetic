//! One wheelset under its axle boxes and the load they carry, on its own on the track.

use kn_couple_traction::{Axle, Wheelset};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Shape, World};
use kn_rail::table::ContactTable;
use kn_rail_network::{Cursor, EdgeId, Heading, Network};
use kn_units::{KilogramMetersSquared, Kilograms, Meters};

use crate::traction::train::profile::RADIUS;
use crate::traction::train::vehicle::Vehicle;

/// The wheels' taping lines either side of the middle, m.
pub(super) const TAPING: f64 = 0.75;
/// The wheelset's mass, kg: `rail.md`'s RL-03 wheelset.
pub(super) const SET: f64 = 1_300.0;

/// Where a wheelset starts: how far along which edge, how far off its centre, m, and its speed, m/s.
pub(super) struct At {
    pub edge: EdgeId,
    pub station: f64,
    pub off: f64,
    pub speed: f64,
}

fn body(world: &mut World, (mass, size): (f64, DVec3), inertia: [f64; 3], pose: Pose, v: [DVec3; 2]) -> Option<BodyId> {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props);
    [desc.velocity, desc.angular_velocity] = v;
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, 1);
    Some(id)
}

/// The wheelset rolling freely from `at`, `boxes` kg riding on its axle. `None` if it cannot be built.
pub(super) fn lone(
    world: &mut World,
    (network, table): (&Network, &ContactTable),
    boxes: f64,
    at: &At,
) -> Option<Vehicle> {
    let station = Meters::new(at.station);
    let f = network.edge(at.edge)?.frame(station);
    let place = DVec3::from(f.position.map(Meters::value))
        + DVec3::from(f.lateral) * at.off
        + DVec3::from(f.up) * table.at(Meters::new(at.off)).lift.value();
    let place = Pose { position: place, rotation: DQuat::from_rotation_arc(DVec3::X, DVec3::from(f.tangent)) };
    let v = DVec3::from(f.tangent) * at.speed;
    // The load rides on the axle's line, a slab drawn like a flat wagon's deck; its inertia is set for the rider it
    // stands for, `0.4 m²` a kilogram across the axle and `0.1 m²` about it.
    let turn = [boxes * 0.4, boxes * 0.4, boxes * 0.1];
    let load = body(world, (boxes, DVec3::new(2.6, 0.4, 2.3)), turn, place, [v, DVec3::ZERO])?;
    let side = SET * (3.0 * TAPING * TAPING + RADIUS * RADIUS) / 3.0;
    let size = DVec3::new(2.0 * RADIUS, 2.0 * RADIUS, 2.0 * TAPING);
    let spin = place.rotation * DVec3::Z * (-at.speed / RADIUS);
    let set = body(world, (SET, size), [side, side, SET * RADIUS * RADIUS / 2.0], place, [v, spin])?;
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
    let joint = world.add_joint(load, set, &hinge).ok()?;
    let cursor = Cursor { edge: at.edge, station, heading: Heading::Up };
    let axle = Axle { body: set, hinge: joint, axis: DVec3::Z };
    let wheelset = Wheelset::new(world, axle, cursor).ok()?;
    Some(Vehicle {
        body: load,
        sets: vec![wheelset],
        frames: Vec::new(),
        boxes: Vec::new(),
        slung: Vec::new(),
        air: None,
        bars: Vec::new(),
        rods: Vec::new(),
        hot: None,
    })
}
