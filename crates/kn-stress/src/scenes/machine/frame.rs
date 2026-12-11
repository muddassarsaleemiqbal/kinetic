//! The machine's frame: the carrier on its outriggers, the slewing superstructure and its counterweight, the
//! six-section boom and its luffing cylinders, and the sheaves and drums its ropes run over.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, CouplingDesc, JointFriction, JointKind, MassProperties, Material, Pose};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Newtons, Radians};

use super::spec::Act;
use crate::rig::{Rig, along, cuboid, cylinder};

/// The boom's resting angle, rad (35°).
pub(super) const BOOM_ANGLE: f64 = 0.610_865_238_198_015_2;
/// Each boom section's length, m, and how far each sticks out of the one below it when retracted.
const SECTION: f64 = 8.0;
const STEP_OUT: f64 = 1.0;

/// The frame's bodies that the other builders hang things on.
pub(super) struct Frame {
    pub(super) chassis: BodyId,
    pub(super) upper: BodyId,
    /// The carrier's length.
    pub(super) length: f64,
    /// The machine's origin.
    pub(super) origin: DVec3,
}

/// A slider cylinder's seal friction: about 300 N for a 40 mm bore, in proportion to the bore's circumference
/// (Parker *O-Ring Handbook* ORD 5700, section 5).
pub(super) fn seal_friction(bore: f64) -> JointFriction {
    JointFriction { force: Newtons::new(300.0 * bore / 0.04), ..JointFriction::default() }
}

/// A slider of `stroke` from `parent` to `child` at `at` along `axis`, with its seals' friction, recorded as a
/// cylinder.
pub(super) fn ram(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    (parent, child): (BodyId, BodyId),
    (at, axis): (DVec3, DVec3),
    (bore, rod, stroke, hose): (f64, f64, f64, f64),
) -> Option<()> {
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(stroke)]) };
    let desc = rig.desc(kind, parent, child, at, axis)?.with_friction(seal_friction(bore));
    let joint = rig.add(parent, child, &desc)?;
    acts.push(Act::cylinder(joint, bore, rod, stroke, hose));
    Some(())
}

/// The carrier frame's walls, m: a welded box girder of 20 mm plate.
const FRAME_WALL: f64 = 0.02;

/// The mass properties of a steel box girder of outer size `size` (its length along x) and walls `wall` thick: the
/// solid of its outline less the solid of its hollow (each axis's moment `m (a² + b²) / 12`; Meriam & Kraige,
/// *Dynamics*, table D/4).
fn box_girder(size: DVec3, wall: f64) -> MassProperties {
    let rho = Material::STEEL.density.value();
    let hollow = DVec3::new(size.x, size.y - 2.0 * wall, size.z - 2.0 * wall);
    let solid = |s: DVec3| {
        let m = rho * s.x * s.y * s.z;
        (
            m,
            [
                m * (s.y * s.y + s.z * s.z) / 12.0,
                m * (s.x * s.x + s.z * s.z) / 12.0,
                m * (s.x * s.x + s.y * s.y) / 12.0,
            ],
        )
    };
    let ((mo, [ox, oy, oz]), (mi, [hx, hy, hz])) = (solid(size), solid(hollow));
    MassProperties {
        mass: Kilograms::new(mo - mi),
        inertia: [ox - hx, oy - hy, oz - hz].map(KilogramMetersSquared::new),
        volume: CubicMeters::new(size.x * size.y * size.z - hollow.x * hollow.y * hollow.z),
    }
}

/// The carrier and its four outriggers (a beam on a cylinder, a jack on a cylinder, a pad on the ground). The
/// carrier's frame is a box girder of 20 mm plate, 0.5 m deep and 1.2 m wide (521 kg a metre), as an all-terrain
/// crane's welded box-section frame; it was a solid slab of that outline, 47 t at scale 1 against its girder's 5.2 t.
pub(super) fn carrier(rig: &mut Rig<'_>, acts: &mut Vec<Act>, origin: DVec3, length: f64) -> Option<BodyId> {
    let o = |x: f64, y: f64, z: f64| origin + DVec3::new(x, y, z);
    let id = DQuat::IDENTITY;
    let size = DVec3::new(length, 0.5, 1.2);
    let frame = BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material::STEEL, Pose::new(o(0.0, 1.6, 0.0), id));
    let chassis = rig.world.add_body(&frame.with_mass(box_girder(size, FRAME_WALL))).ok()?;
    rig.world.set_group(chassis, rig.group);
    let reach = length / 2.0 - 0.6;
    for (x, side) in [(-reach, -1.0), (-reach, 1.0), (reach, -1.0), (reach, 1.0)] {
        let beam = rig.part(cuboid(0.3, 0.3, 1.6), Material::STEEL, o(x, 1.6, side * 1.3), id)?;
        ram(rig, acts, (chassis, beam), (o(x, 1.6, side * 1.3), DVec3::Z * side), (0.1, 0.06, 1.0, 6.0))?;
        let jack = rig.part(cuboid(0.25, 1.5, 0.25), Material::STEEL, o(x, 0.85, side * 2.0), id)?;
        ram(rig, acts, (beam, jack), (o(x, 1.0, side * 2.0), -DVec3::Y), (0.2, 0.14, 0.5, 7.0))?;
        let pad = rig.part(cylinder(0.4, 0.1), Material::STEEL, o(x, 0.051, side * 2.0), along(DVec3::Y))?;
        rig.joint(JointKind::Fixed, jack, pad, o(x, 0.1, side * 2.0), DVec3::Y)?;
    }
    Some(chassis)
}

/// The superstructure on its slewing ring (a hinge geared to a motor's pinion), and its counterweight.
pub(super) fn upper(rig: &mut Rig<'_>, acts: &mut Vec<Act>, chassis: BodyId, origin: DVec3) -> Option<BodyId> {
    let o = |x: f64, y: f64, z: f64| origin + DVec3::new(x, y, z);
    let id = DQuat::IDENTITY;
    let upper = rig.part(cuboid(4.0, 0.6, 2.2), Material::ALUMINIUM, o(1.0, 2.15, 0.0), id)?;
    let slew_kind = JointKind::Hinge { limits: None };
    let slew_desc = rig.desc(slew_kind, chassis, upper, o(1.0, 1.85, 0.0), DVec3::Y)?;
    let slew = rig.add(chassis, upper, &slew_desc)?;
    let weight = rig.part(cuboid(1.0, 1.2, 2.2), Material::STEEL, o(-0.5, 3.05, 0.0), id)?;
    rig.joint(JointKind::Fixed, upper, weight, o(-0.5, 2.45, 0.0), DVec3::X)?;
    let pinion = rig.part(cylinder(0.15, 0.3), Material::STEEL, o(2.0, 2.15, 0.9), along(DVec3::Y))?;
    let drive = rig.joint(slew_kind, upper, pinion, o(2.0, 2.15, 0.9), DVec3::Y)?;
    // A 100-tooth ring and a 10-tooth pinion: 100 θ_slew + 10 θ_pinion stays constant.
    rig.world.add_coupling(&CouplingDesc { terms: vec![(slew, 100.0), (drive, 10.0)] }).ok()?;
    acts.push(Act::motor(drive, 250.0, 5.0));
    Some(upper)
}

/// The six-section boom on its luffing hinge, five telescoping cylinders, two pinned luffing cylinders, and the
/// tip's sheaves. Returns the last section, the tip, the sheaves (main, auxiliary) and the base section.
pub(super) fn boom(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    upper: BodyId,
    origin: DVec3,
) -> Option<(BodyId, DVec3, [BodyId; 2], BodyId)> {
    let o = |x: f64, y: f64, z: f64| origin + DVec3::new(x, y, z);
    let dir = DVec3::new(libm::cos(BOOM_ANGLE), libm::sin(BOOM_ANGLE), 0.0);
    let up = DVec3::new(-dir.y, dir.x, 0.0);
    let pivot = o(2.6, 2.6, 0.0);
    let turn = along(dir);
    let mut prev = upper;
    let mut base = upper;
    let mut scale = 1.0;
    for i in 0..6_u32 {
        let centre = pivot + dir * (SECTION / 2.0 + STEP_OUT * f64::from(i));
        let section = rig.part(cuboid(SECTION, 0.6 * scale, 0.45 * scale), Material::ALUMINIUM, centre, turn)?;
        if i == 0 {
            let limits = Some([Radians::new(-0.5), Radians::new(0.9)]);
            rig.joint(JointKind::Hinge { limits }, upper, section, pivot, DVec3::Z)?;
            base = section;
        } else {
            ram(rig, acts, (prev, section), (centre, dir), (0.12, 0.08, 5.5, 14.0))?;
        }
        prev = section;
        scale *= 0.88;
    }
    let tip = pivot + dir * (SECTION + STEP_OUT * 5.0);
    // The luffing cylinders' barrels pin to the superstructure below and ahead of the hinge, so the boom's weight
    // shortens them and the bottom stop holds it.
    for side in [-0.4, 0.4] {
        luff_cylinder(rig, acts, (upper, base), (o(2.9, 1.9, side), pivot + dir * 3.2 - up * 0.35 + DVec3::Z * side))?;
    }
    let mut sheaves = [prev; 2];
    for (slot, (radius, lift, z)) in sheaves.iter_mut().zip([(0.45, 0.5, 0.0), (0.35, 0.45, 0.45)]) {
        let at = tip + up * lift + DVec3::Z * z;
        *slot = sheave(rig, prev, at, radius)?;
    }
    Some((prev, tip, sheaves, base))
}

/// A sheave's groove: its width, m, for the 20 mm hoist rope (40 mm across) with 5 mm each side, and its flanges'
/// height above the groove's root and their thickness. A rope sheave's groove holds the rope in its plane: ISO 4309
/// and the usual practice (Feyrer, *Wire Ropes*, 2nd ed., 2015, section 5.4) give a groove radius of 0.53 to 0.55
/// times the rope's diameter, flanges at least 1.5 diameters deep. A flat rim 150 mm wide let the rope's links, spun by
/// friction about their own axes, walk sideways off it.
const GROOVE: f64 = 0.05;
const FLANGE_DEPTH: f64 = 0.06;
const FLANGE_THICKNESS: f64 = 0.02;

/// A grooved sheave of root `radius` hinged to `parent` at `at` about z: the groove's root, and a flange welded to each
/// side of it.
fn sheave(rig: &mut Rig<'_>, parent: BodyId, at: DVec3, radius: f64) -> Option<BodyId> {
    let root = rig.part(cylinder(radius, GROOVE), Material::STEEL, at, along(DVec3::Z))?;
    rig.joint(JointKind::Hinge { limits: None }, parent, root, at, DVec3::Z)?;
    for side in [-1.0, 1.0] {
        let face = at + DVec3::Z * (side * GROOVE / 2.0);
        let centre = face + DVec3::Z * (side * FLANGE_THICKNESS / 2.0);
        let flange =
            rig.part(cylinder(radius + FLANGE_DEPTH, FLANGE_THICKNESS), Material::STEEL, centre, along(DVec3::Z))?;
        rig.joint(JointKind::Fixed, root, flange, face, DVec3::Z)?;
    }
    Some(root)
}

/// A pinned cylinder from point `p` on `parent` to point `q` on `child`: a barrel hinged at `p`, a rod sliding in
/// it, hinged to the child at `q` (closing a loop). Retracted at its present length; strokes `stroke` more.
pub(super) fn pinned(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    (parent, child): (BodyId, BodyId),
    (p, q): (DVec3, DVec3),
    (bore, rod, stroke, hose): (f64, f64, f64, f64),
) -> Option<()> {
    let length = (q - p).length();
    let u = (q - p).normalize_or(DVec3::X);
    let turn = along(u);
    let barrel = rig.part(cylinder(bore / 2.0 + 0.01, 0.55 * length), Material::STEEL, p + u * 0.275 * length, turn)?;
    let rod_body = rig.part(cylinder(rod / 2.0, 0.55 * length), Material::STEEL, q - u * 0.275 * length, turn)?;
    rig.joint(JointKind::Hinge { limits: None }, parent, barrel, p, DVec3::Z)?;
    ram(rig, acts, (barrel, rod_body), (q, u), (bore, rod, stroke, hose))?;
    rig.joint(JointKind::Hinge { limits: None }, rod_body, child, q, DVec3::Z)?;
    Some(())
}

fn luff_cylinder(rig: &mut Rig<'_>, acts: &mut Vec<Act>, bodies: (BodyId, BodyId), pins: (DVec3, DVec3)) -> Option<()> {
    pinned(rig, acts, bodies, pins, (0.2, 0.14, 0.4 * (pins.1 - pins.0).length(), 8.0))
}
