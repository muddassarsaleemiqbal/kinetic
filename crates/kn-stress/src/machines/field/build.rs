//! The field tractor's bodies and joints: a chassis on four wheels, its driveline's shafts hinged in it, and a
//! mounted plough on a compliant hitch.
//!
//! The tractor is an estimate of a 90 kW two-wheel-drive tractor of MECH-05's engine's class, ballasted for
//! ploughing (none of these figures is one maker's): a 5,600 kg chassis (engine, box, cab and ballast), 650/65R38
//! rear and 540/65R28 front tyres on 300 kg and 120 kg wheels, a 2.6 m wheelbase with the chassis's centre 1.2 m ahead
//! of the rear axle and 1.0 m up, both tracks 1.8 m.
//!
//! The driveline's shafts are bodies hinged in the chassis about its lateral axis, so their reactions pitch it as a
//! rear axle's do. The rear wheels' hinges turn positive rolling forward (about `−z`), so the driveline's shafts all
//! turn positive driving forward.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonSecondsPerMeter, NewtonsPerMeter};

/// The chassis's mass, kg.
pub const CHASSIS: f64 = 5_600.0;
/// A rear wheel's mass with its tyre, kg.
pub const REAR_WHEEL: f64 = 300.0;
/// A front wheel's mass with its tyre, kg.
pub const FRONT_WHEEL: f64 = 120.0;
/// The mounted plough's mass, kg.
pub const PLOUGH: f64 = 1_000.0;
/// The wheelbase, m.
pub const WHEELBASE: f64 = 2.6;
/// The track, front and rear, m.
pub const TRACK: f64 = 1.8;
/// The chassis's centre ahead of the rear axle and above the ground, m.
const CENTRE: [f64; 2] = [1.2, 1.0];
/// The hitch's point behind the rear axle and above the ground, m.
const HITCH: [f64; 2] = [-1.2, 0.5];
/// The hitch's stiffness, N/m, and its damping's share of critical on the plough: a three-point linkage's lower
/// links and their sway (an estimate; it puts the plough's mode near 6.5 Hz, well under the engine's firing).
const HITCH_STIFFNESS: f64 = 2.0e6;
const HITCH_DAMPING: f64 = 0.5;

/// The bodies and joints of a field tractor.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Frame {
    /// The chassis.
    pub chassis: BodyId,
    /// Rear left, rear right, front left, front right.
    pub wheels: [BodyId; 4],
    /// Their hinges to the chassis, in the same order.
    pub hubs: [JointId; 4],
    /// The mounted plough.
    pub plough: BodyId,
    /// Its slider on the chassis along the tractor's length, the hitch's spring on it.
    pub hitch: JointId,
}

/// The hitch's spring: its stiffness and damping, N/m and N·s/m.
#[must_use]
pub fn hitch_spring() -> (f64, f64) {
    (HITCH_STIFFNESS, 2.0 * HITCH_DAMPING * libm::sqrt(HITCH_STIFFNESS * PLOUGH))
}

fn add(
    world: &mut World,
    (shape, mass, inertia): (Shape, f64, [f64; 3]),
    pose: Pose,
    motion: [DVec3; 2],
) -> Option<BodyId> {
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
    let id = world.add_body(&desc).ok()?;
    // The tractor's bodies overlap in its chassis; none touches another, and the ground is the tyres' rows'.
    world.set_group(id, 1);
    Some(id)
}

fn cuboid(mass: f64, [l, h, w]: [f64; 3]) -> (Shape, f64, [f64; 3]) {
    let inertia = [mass * (h * h + w * w) / 12.0, mass * (l * l + w * w) / 12.0, mass * (l * l + h * h) / 12.0];
    (Shape::cuboid(DVec3::new(l, h, w)), mass, inertia)
}

/// A wheel of `mass` and radius `r` as a disc with its tyre's mass at 0.8 of its radius (a wheel's mass lies mostly
/// in its tyre's beads and tread).
fn wheel(mass: f64, r: f64, width: f64) -> (Shape, f64, [f64; 3]) {
    let polar = mass * 0.64 * r * r;
    let side = 0.5 * polar + mass * width * width / 12.0;
    (Shape::cuboid(DVec3::new(2.0 * r, 2.0 * r, width)), mass, [side, side, polar])
}

/// The tractor facing `+x` with its rear axle over `at` on level ground (its height the ground's), rolling at `speed`
/// m/s, its rear wheels' free radius `rear` and its front wheels' `front`, m.
pub fn frame(world: &mut World, at: DVec3, speed: f64, (rear, front): (f64, f64)) -> Option<Frame> {
    let ahead = DVec3::X * speed;
    let [cx, cy] = CENTRE;
    let centre = at + DVec3::new(cx, cy, 0.0);
    let chassis = add(world, cuboid(CHASSIS, [3.6, 1.2, 1.2]), Pose::at(centre), [ahead, DVec3::ZERO])?;
    let mut wheels = Vec::with_capacity(4);
    let mut hubs = Vec::with_capacity(4);
    for (x, z) in [(0.0, 1.0), (0.0, -1.0), (WHEELBASE, 1.0), (WHEELBASE, -1.0)] {
        let (r, mass, width) = if x > 0.0 { (front, FRONT_WHEEL, 0.54) } else { (rear, REAR_WHEEL, 0.65) };
        let hub = at + DVec3::new(x, r, z * TRACK / 2.0);
        let spin = DVec3::Z * (-speed / r);
        let body = add(world, wheel(mass, r, width), Pose::at(hub), [ahead, spin])?;
        // Rolling forward turns a wheel about `−z`: the hinge's positive way.
        let hinge = JointDesc::new(JointKind::Hinge { limits: None }, hub - centre, DVec3::ZERO, -DVec3::Z);
        hubs.push(world.add_joint(chassis, body, &hinge).ok()?);
        wheels.push(body);
    }
    let [hx, hy] = HITCH;
    let hitched = at + DVec3::new(hx, hy, 0.0);
    let plough = add(world, cuboid(PLOUGH, [1.6, 0.6, 1.2]), Pose::at(hitched), [ahead, DVec3::ZERO])?;
    let (k, c) = hitch_spring();
    let spring = Compliance {
        linear_stiffness: NewtonsPerMeter::new(k),
        linear_damping: NewtonSecondsPerMeter::new(c),
        ..Compliance::default()
    };
    let slide = JointKind::Slider { limits: Some([Meters::new(-0.2), Meters::new(0.2)]) };
    let link = JointDesc::new(slide, hitched - centre, DVec3::ZERO, DVec3::X).with_compliance(spring);
    let hitch = world.add_joint(chassis, plough, &link).ok()?;
    Some(Frame { chassis, wheels: wheels.try_into().ok()?, hubs: hubs.try_into().ok()?, plough, hitch })
}

/// A driveline shaft of `inertia` kg·m² about the chassis's lateral axis, hinged in `chassis` at `local`, turning at
/// `rate` rad/s (positive about `−z`) while the chassis moves at `speed` m/s.
pub fn shaft(
    world: &mut World,
    chassis: BodyId,
    local: DVec3,
    inertia: f64,
    (rate, speed): (f64, f64),
) -> Option<JointId> {
    let pose = world.pose(chassis)?;
    let at = pose.position + pose.rotation * local;
    let props =
        (Shape::Sphere { radius: Meters::new(0.05) }, 1.0, [0.5 * inertia + 0.01, 0.5 * inertia + 0.01, inertia]);
    let body =
        add(world, props, Pose { position: at, rotation: DQuat::IDENTITY }, [DVec3::X * speed, -DVec3::Z * rate])?;
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, local, DVec3::ZERO, -DVec3::Z);
    world.add_joint(chassis, body, &hinge).ok()
}
