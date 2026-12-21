//! C3's vehicles: a carbody on two bogies, each bogie's frame turning on a centre pin under the body (a hinge about
//! the body's up axis) and carrying its wheelsets in its axle boxes (a hinge about each axle). No springs: the bodies
//! ride rigidly on their wheelsets, which is how `kn-couple-traction`'s RL-04 to RL-06 wagons ride.
//!
//! - **Wagon:** a four-axle wagon of 90 t gross, 22.5 t an axle, EN 15528's line category D, 15 m over its couplers,
//!   its bogie centres 10 m apart and each bogie's axles 1.8 m.
//! - **Locomotive:** a six-axle Co'Co' of 135 t, 22.5 t an axle too, 22 m over its couplers, its bogie centres 13 m
//!   apart and each bogie's axles 1.9 m.
//!
//! A wheelset is 1.3 t on a wagon and 3 t on a locomotive (its traction motor's share), a bogie frame 2 t and 6 t;
//! these and the lengths are estimates for vehicles of their kind, not one vehicle's figures. Every body is a box of
//! uniform density; a wheelset's polar moment is its two wheels' as discs of the rolling radius.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Shape, World};
use kn_rail_network::{Cursor, EdgeId, Heading, Network};
use kn_units::{KilogramMetersSquared, Kilograms, Meters};

use super::profile::RADIUS;
use kn_couple_traction::{Axle, Wheelset};

/// The wheels' taping lines either side of a wheelset's middle.
const TAPING: f64 = 0.75;
/// How far a bogie frame's centre sits over its axles.
const FRAME: f64 = 0.3;

/// A kind of vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Design {
    /// Over its couplers' pivots plus a metre: the spacing of two such vehicles' centres.
    pub length: f64,
    /// The carbody's mass, kg.
    pub body: f64,
    /// The carbody's box: length, height, width.
    pub size: [f64; 3],
    /// The carbody's centre over the rails.
    pub deck: f64,
    /// Each bogie's centre from the body's middle.
    pub pivot: f64,
    /// Axles a bogie.
    pub axles: u32,
    /// Between a bogie's neighbouring axles.
    pub spacing: f64,
    /// A bogie frame's mass, kg.
    pub frame: f64,
    /// A wheelset's mass, kg.
    pub set: f64,
}

/// A four-axle wagon of 90 t.
pub const WAGON: Design = Design {
    length: 15.0,
    body: 90_000.0 - 2.0 * 2_000.0 - 4.0 * 1_300.0,
    size: [14.0, 3.0, 2.9],
    deck: 2.2,
    pivot: 5.0,
    axles: 2,
    spacing: 1.8,
    frame: 2_000.0,
    set: 1_300.0,
};

/// A six-axle locomotive of 135 t.
pub const LOCOMOTIVE: Design = Design {
    length: 22.0,
    body: 135_000.0 - 2.0 * 6_000.0 - 6.0 * 3_000.0,
    size: [21.0, 3.5, 3.0],
    deck: 2.4,
    pivot: 6.5,
    axles: 3,
    spacing: 1.9,
    frame: 6_000.0,
    set: 3_000.0,
};

impl Design {
    /// Its whole mass, kg.
    #[must_use]
    pub fn mass(&self) -> f64 {
        let axles = f64::from(2 * self.axles);
        self.body + 2.0 * self.frame + axles * self.set
    }

    /// Where its coupler's pivot is from its middle, along it.
    #[must_use]
    pub fn reach(&self) -> f64 {
        0.5 * (self.length - 1.0)
    }
}

/// A vehicle on the track.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Vehicle {
    /// Its carbody.
    pub body: BodyId,
    /// Its wheelsets, leading first, the first bogie's before the second's.
    pub sets: Vec<Wheelset>,
}

/// Where a vehicle is laid: on which edge of which network, its middle how far along it, rolling at what speed, its
/// wheelsets how high over the rails' datum.
pub struct Laid<'a> {
    /// The network.
    pub network: &'a Network,
    /// The edge, straight and level for the vehicle's length.
    pub edge: EdgeId,
    /// The middle's station on it.
    pub mid: f64,
    /// The speed along it, m/s.
    pub speed: f64,
    /// The wheelsets' centres over the rails' datum.
    pub lift: f64,
}

fn body(world: &mut World, (mass, size): (f64, [f64; 3]), pose: Pose, velocity: (DVec3, DVec3)) -> Option<BodyId> {
    let [l, h, w] = size;
    let shape = Shape::cuboid(DVec3::new(l, h, w));
    let inertia = [mass * (h * h + w * w) / 12.0, mass * (l * l + w * w) / 12.0, mass * (l * l + h * h) / 12.0];
    body_with(world, (shape, mass, inertia), pose, velocity)
}

fn body_with(
    world: &mut World,
    (shape, mass, inertia): (Shape, f64, [f64; 3]),
    pose: Pose,
    (velocity, spin): (DVec3, DVec3),
) -> Option<BodyId> {
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props);
    desc.velocity = velocity;
    desc.angular_velocity = spin;
    let id = world.add_body(&desc).ok()?;
    // A train's bodies overlap at their ends and inside their bogies; none touches another.
    world.set_group(id, 1);
    Some(id)
}

/// Adds a vehicle of `design` to `world` where `laid` says. `None` if the world refuses a body or a joint.
pub fn add(world: &mut World, design: &Design, laid: &Laid<'_>) -> Option<Vehicle> {
    let f = laid.network.edge(laid.edge)?.frame(Meters::new(laid.mid));
    let (tangent, up) = (DVec3::from(f.tangent), DVec3::from(f.up));
    let origin = DVec3::from(f.position.map(Meters::value));
    let tilt = DQuat::from_rotation_arc(DVec3::X, tangent);
    let v = tangent * laid.speed;
    let place = Pose { position: origin + up * design.deck, rotation: tilt };
    let carbody = body(world, (design.body, design.size), place, (v, DVec3::ZERO))?;
    let mut sets = Vec::new();
    for pivot in [design.pivot, -design.pivot] {
        let centre = origin + tangent * pivot + up * (laid.lift + FRAME);
        let size = [design.spacing * f64::from(design.axles), 0.6, 2.2];
        let frame = body(world, (design.frame, size), Pose { position: centre, rotation: tilt }, (v, DVec3::ZERO))?;
        let pin = JointDesc::new(
            JointKind::Hinge { limits: None },
            DVec3::new(pivot, laid.lift + FRAME - design.deck, 0.0),
            DVec3::ZERO,
            DVec3::Y,
        );
        world.add_joint(carbody, frame, &pin).ok()?;
        let first = 0.5 * design.spacing * f64::from(design.axles.saturating_sub(1));
        for k in 0..design.axles {
            let x = first - design.spacing * f64::from(k);
            sets.push(wheelset(world, design, laid, (frame, pivot, x))?);
        }
    }
    Some(Vehicle { body: carbody, sets })
}

/// A wheelset under `frame`, `x` along it from its centre, which is `pivot` from the vehicle's middle.
fn wheelset(
    world: &mut World,
    design: &Design,
    laid: &Laid<'_>,
    (frame, pivot, x): (BodyId, f64, f64),
) -> Option<Wheelset> {
    let station = laid.mid + pivot + x;
    let f = laid.network.edge(laid.edge)?.frame(Meters::new(station));
    let (tangent, up) = (DVec3::from(f.tangent), DVec3::from(f.up));
    let tilt = DQuat::from_rotation_arc(DVec3::X, tangent);
    let at = Pose { position: DVec3::from(f.position.map(Meters::value)) + up * laid.lift, rotation: tilt };
    let m = design.set;
    let side = m * (3.0 * TAPING * TAPING + RADIUS * RADIUS) / 3.0;
    let shape = Shape::cuboid(DVec3::new(2.0 * RADIUS, 2.0 * RADIUS, 2.0 * TAPING));
    // Rolling forward turns a wheelset back about its axle, the track's lateral: `ω = −v / r`.
    let spin = tilt * DVec3::Z * (-laid.speed / RADIUS);
    let set = body_with(world, (shape, m, [side, side, m * RADIUS * RADIUS / 2.0]), at, (tangent * laid.speed, spin))?;
    let boxes = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(x, -FRAME, 0.0), DVec3::ZERO, DVec3::Z);
    let hinge = world.add_joint(frame, set, &boxes).ok()?;
    let cursor = Cursor { edge: laid.edge, station: Meters::new(station), heading: Heading::Up };
    Wheelset::new(world, Axle { body: set, hinge, axis: DVec3::Z }, cursor).ok()
}
