//! The baler's bodies and joints.

use kn_couple_traction::Tyre;
use kn_crop::{Chamber, Channel, Crop, Pickup};
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    Assembly, BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, MassProperties, Material,
    Part, Parts as Shapes, Pose, RowSide, Settings, Shape, World,
};
use kn_tyre::size::{Designation, Generated};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, Pascals, Seconds};

use kn_couple_machines::PtoEnd;

use super::{Baler, BalerReading, DT, Hill, Limiter, Parts, PtoRig, SWATH, Stage, Works};
use crate::traction::crawler::{body, box_inertia};

/// The tractor, kg and m, how high its middle is, and its drawbar's pin from its middle.
const TRACTOR: (f64, DVec3) = (6_000.0, DVec3::new(4.0, 1.4, 1.6));
const STANDS: f64 = 1.4;
const PIN: DVec3 = DVec3::new(-2.6, -0.9, 0.0);
/// How far the hitch and the pick-up are behind the tractor's middle, m.
pub(super) const HITCH: f64 = 2.6;
pub(super) const PICKS: f64 = HITCH + 2.0;
/// The PTO stub's joint and the baler's gearbox's, ahead of the hitch and over the ground, m.
const STUB: (f64, f64) = (0.5, 0.68);
const BOX: (f64, f64) = (-0.6, 0.72);
/// The chamber's axis from the hitch, m, back and over the ground; and the axle's.
const AXIS: DVec3 = DVec3::new(-2.9, 1.05, 0.0);
const AXLE: f64 = -2.75;
/// The baler, empty and without its gate, kg; its middle over the ground and behind the hitch, m; and the box it turns as.
const WEIGHS: f64 = 1_900.0;
const MIDDLE: DVec3 = DVec3::new(-2.4, 0.95, 0.0);
const TURNS: DVec3 = DVec3::new(2.6, 1.2, 1.4);
/// What the empty baler is to the PTO: its rotor's, rollers' and chains' inertia, kg·m² (an estimate), and the drag, N·m·s/rad, that takes the 2.5 kW which ASABE D497.5 has for a fixed chamber baler's.
pub(super) const EMPTY: (f64, f64) = (8.0, 0.78);
/// The gate, kg and m, how far behind the chamber's axis its plate is, and its hinge from that axis.
const GATE: (f64, DVec3) = (350.0, DVec3::new(0.08, 1.25, 1.24));
const BEHIND: f64 = 0.74;
const HINGE: DVec3 = DVec3::new(-0.2, 0.72, 0.0);
/// The wheels' track, m; and a wheel with its tyre, kg, and its inertia across and about its axle, kg·m².
const TRACK: f64 = 2.05;
const WHEEL: (f64, [f64; 2]) = (110.0, [9.0, 14.0]);
/// The lightest that a bale is taken as, kg: the first armful of crop.
const LEAST: f64 = 15.0;
/// How dense crop tumbles in the chamber before it fills it: what a tenth of a kilopascal brings it to.
const LOOSE: Pascals = Pascals::new(100.0);
/// How long the pieces are that the swath is shown in, m, and how many lie ahead.
pub(super) const PIECE: f64 = 1.0;
const PIECES: u32 = 40;

/// How far out `mass` kilograms of `crop` reach in `chamber`, m.
pub(super) fn fills(chamber: &Chamber, crop: &Crop, mass: f64) -> f64 {
    let area = mass.max(LEAST) / crop.density(LOOSE).value() / chamber.width.value();
    libm::sqrt(area / core::f64::consts::PI).min(chamber.radius.value())
}

/// A bale of `mass` kilograms, `r` out and `wide`, about its own `x`.
pub(super) fn bale(mass: f64, r: f64, wide: f64) -> Option<Assembly> {
    let mass = mass.max(LEAST);
    let about = 0.5 * mass * r * r;
    let across = 0.5 * about + mass * wide * wide / 12.0;
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * wide), radius: Meters::new(r) };
    Some(Assembly {
        parts: Shapes::new(vec![Part::new(shape, DVec3::ZERO)])?,
        mass: Kilograms::new(mass),
        centre: DVec3::ZERO,
        inertia: DMat3::from_diagonal(DVec3::new(about, across, across)),
    })
}

/// A new bale hung in the chamber of `chassis`: its body, its hinge, whose turn the way the rollers take it is positive, and the row that turns it.
pub(super) fn turning(world: &mut World, chassis: BodyId) -> Option<(BodyId, JointId, ExternalRowId)> {
    let from = world.pose(chassis)?;
    let (v, w) = world.velocity(chassis)?;
    let place = AXIS - MIDDLE;
    // The bale's own axis lies across the baler.
    let turn = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    let pose = from.compose(&Pose::new(place, turn));
    let made = bale(LEAST, fills(&Chamber::BALER, &Crop::HAY, LEAST), Chamber::BALER.width.value())?;
    let (shape, inertia) = (made.parts.part(0)?.shape, made.inertia);
    let inertia = [inertia.x_axis.x, inertia.y_axis.y, inertia.z_axis.z].map(KilogramMetersSquared::new);
    let mass = MassProperties { mass: made.mass, inertia, volume: shape.volume() };
    let mut desc = BodyDesc::dynamic(shape, Material::WOOD, pose).with_mass(mass);
    (desc.velocity, desc.angular_velocity) = (v + w.cross(pose.position - from.position), w);
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, 1);
    // Down at its front, where the crop comes in, up behind: let go, it rolls off backward.
    let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, place, DVec3::ZERO, DVec3::Z);
    hinge.frame_child = turn.inverse() * hinge.frame_parent;
    let hinge = world.add_joint(chassis, id, &hinge).ok()?;
    let row = [RowSide::Joint { joint: hinge, j: DVec3::X }];
    let row = world.add_external_row(&row, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()?;
    Some((id, hinge, row))
}

/// A piece of swath on `hill` whose far end is `end` along, to look at.
pub(super) fn swath(world: &mut World, hill: Hill, end: f64) -> Option<BodyId> {
    let size = DVec3::new(PIECE, SWATH.1, 1.3);
    let at = hill.turn() * DVec3::new(end - 0.5 * PIECE, 0.5 * SWATH.1, 0.0);
    let id = world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::WOOD, Pose::new(at, hill.turn()))).ok()?;
    world.set_group(id, 1);
    Some(id)
}

/// The heap that a bale with nothing round it falls to, under `at`.
pub(super) fn heap(world: &mut World, hill: Hill, at: DVec3) -> Option<BodyId> {
    let on = hill.turn().inverse() * at;
    let size = DVec3::new(1.9, 0.5, 1.5);
    let at = hill.turn() * DVec3::new(on.x, 0.5 * size.y, on.z);
    let id = world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::WOOD, Pose::new(at, hill.turn()))).ok()?;
    world.set_group(id, 1);
    Some(id)
}

/// The baler's frame: its drawbar, the chamber's front and its sides, and the pick-up under them.
fn frame() -> Option<Assembly> {
    let [x, y, z] = box_inertia(WEIGHS, TURNS);
    let part = |size: DVec3, at: DVec3| Part::new(Shape::cuboid(size), at - MIDDLE);
    let side = |z: f64| part(DVec3::new(1.3, 1.3, 0.05), AXIS + DVec3::Z * z);
    let parts = vec![
        part(DVec3::new(1.9, 0.14, 0.2), DVec3::new(-0.95, 0.62, 0.0)),
        part(DVec3::new(0.12, 1.2, 1.25), AXIS + DVec3::X * 0.76),
        side(-0.66),
        side(0.66),
        part(DVec3::new(0.3, 0.3, 1.9), DVec3::new(-1.95, 0.27, 0.0)),
    ];
    Some(Assembly {
        parts: Shapes::new(parts)?,
        mass: Kilograms::new(WEIGHS),
        centre: DVec3::ZERO,
        inertia: DMat3::from_diagonal(DVec3::new(x, y, z)),
    })
}

/// The bodies, the tractor's middle over the origin of `hill`.
fn parts(world: &mut World, hill: Hill) -> Option<Parts> {
    let on = |p: DVec3| Pose::new(hill.turn() * p, hill.turn());
    let hinge = |a: DVec3, b: DVec3, axis: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, a, b, axis);
    let (mass, size) = TRACTOR;
    let at = on(DVec3::Y * STANDS);
    let tractor = body(world, (mass, size), box_inertia(mass, size), at, 1)?;
    let mut steers = None;
    for (axis, turns) in [(DVec3::Y, false), (DVec3::Z, false), (DVec3::X, true), (DVec3::Z, true), (DVec3::Y, true)] {
        let axis = hill.turn() * axis;
        let (force, moment) = if turns { (DVec3::ZERO, axis) } else { (axis, DVec3::ZERO) };
        let side = RowSide::Body { body: tractor, force, point: at.position, moment };
        steers = world.add_external_row(&[side], ExternalKind::Bounded { cap: 1.0e8, slope: 0.0, rate: 0.0 }).ok();
        steers?;
    }
    let steers = steers?;
    let ahead = RowSide::Body { body: tractor, force: hill.turn() * DVec3::X, point: at.position, moment: DVec3::ZERO };
    let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
    let drives = world.add_external_row(&[ahead], still).ok()?;
    // All that follows is measured from the hitch, over the ground.
    let hitch = DVec3::new(PIN.x, 0.0, 0.0);
    let chassis = body(world, (WEIGHS, TURNS), box_inertia(WEIGHS, TURNS), on(hitch + MIDDLE), 1)?;
    if !world.reshape(chassis, &frame()?) {
        return None;
    }
    let pin = DVec3::new(0.0, STANDS + PIN.y, 0.0) - MIDDLE;
    world.add_joint(tractor, chassis, &JointDesc::new(JointKind::Ball, PIN, pin, DVec3::Y)).ok()?;
    let size = Generated::from(&Designation::parse("480/45R17 146A8")?, None)?;
    let mut tyres = Vec::with_capacity(2);
    for z in [-0.5 * TRACK, 0.5 * TRACK] {
        let at = DVec3::new(AXLE, size.free.value() - 0.02, z);
        let turn = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let (mass, [across, about]) = WHEEL;
        let shape = Shape::Cylinder { half_length: Meters::new(0.15), radius: Meters::new(0.3) };
        let inertia = [about, across, across].map(KilogramMetersSquared::new);
        let mass = MassProperties { mass: Kilograms::new(mass), inertia, volume: shape.volume() };
        let pose = Pose::new(hill.turn() * (hitch + at), hill.turn() * turn);
        let wheel = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(mass)).ok()?;
        world.set_group(wheel, 1);
        let mut desc = hinge(at - MIDDLE, DVec3::ZERO, -DVec3::Z);
        desc.frame_child = turn.inverse() * desc.frame_child;
        let hub = world.add_joint(chassis, wheel, &desc).ok()?;
        tyres.push(Tyre::new(world, (wheel, hub), DVec3::X, size, size.placard).ok()?);
    }
    let plate = AXIS - DVec3::X * BEHIND;
    let (mass, size) = GATE;
    let door = body(world, (mass, size), box_inertia(mass, size), on(hitch + plate), 1)?;
    let top = AXIS + HINGE;
    // It swings up behind: about the way that takes what hangs back of its hinge upward.
    let gate = world.add_joint(chassis, door, &hinge(top - MIDDLE, top - plate, DVec3::NEG_Z)).ok()?;
    let turning = Some(turning(world, chassis)?);
    Some(Parts { tractor, drives, steers, tyres: tyres.try_into().ok()?, chassis, door, gate, turning })
}

impl Baler {
    /// Where its works stand, and how far they have gone.
    #[must_use]
    pub fn seen(&self) -> Works {
        Works {
            tractor: self.parts.tractor,
            stands: STANDS,
            pin: PIN,
            chassis: self.parts.chassis,
            door: self.parts.door,
            axis: AXIS - MIDDLE,
            behind: DVec3::X * BEHIND,
            picks: DVec3::new(HITCH - PICKS, 0.27, 0.0) - MIDDLE,
            gearbox: DVec3::new(BOX.0, BOX.1, 0.0) - MIDDLE,
            chamber: [self.chamber.radius.value(), self.chamber.width.value()],
            along: self.along(),
            goes: self.goes,
            rolled: self.rolled,
            rolls: self.pto.reading().rotor_rpm.max(0.0) / super::AT * self.chamber.speed.value(),
            tines: self.pickup.tines.value() / self.chamber.speed.value(),
            nets: matches!(self.stage, Stage::Wrapping(_)),
        }
    }

    /// The baler on ground that climbs ahead by `slope`, rad, its engine running and its PTO being let in. `None` if a part cannot be built.
    #[must_use]
    pub fn new(slope: f64) -> Option<Self> {
        let hill = Hill(slope);
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let slab = Pose::new(hill.turn() * DVec3::Y * -0.5, hill.turn());
        let slab = BodyDesc::fixed(Shape::cuboid(DVec3::new(4_000.0, 1.0, 60.0)), Material::CONCRETE, slab);
        world.add_body(&slab).ok()?;
        let parts = parts(&mut world, hill)?;
        // The first begins a little before the pick-up's own face, not in one plane with it.
        let ends = (1..=PIECES).map(|i| f64::from(i) * PIECE - PICKS + 0.02);
        let swath = ends.filter_map(|end| Some((end, swath(&mut world, hill, end)?))).collect();
        let ends = [
            PtoEnd { body: parts.tractor, at: DVec3::new(PIN.x + STUB.0, STUB.1 - STANDS, 0.0), axis: DVec3::NEG_X },
            PtoEnd { body: parts.chassis, at: DVec3::new(BOX.0, BOX.1, 0.0) - MIDDLE, axis: DVec3::NEG_X },
        ];
        let mut pto = PtoRig::between(&mut world, ends, Limiter::Cam, EMPTY)?;
        pto.toggle();
        Some(Self {
            world,
            parts,
            hill,
            pto,
            pickup: Pickup { height: Meters::new(0.03), tines: MetersPerSecond::new(3.0) },
            channel: Channel::BALER,
            chamber: Chamber::BALER,
            crop: Crop::HAY,
            mass: 0.0,
            given: 0.0,
            layers: 3,
            stage: Stage::Baling,
            stops: false,
            turn: 0,
            refit: false,
            lump: 0.0,
            left: 0.0,
            goes: 0.0,
            rolled: 0.0,
            time: 0.0,
            swath,
            lying: Vec::new(),
            apart: 0,
            reading: BalerReading::default(),
        })
    }
}
