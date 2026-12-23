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
    pub(super) upper: BodyId,
    /// The machine's origin.
    pub(super) origin: DVec3,
}

/// A slider cylinder's seal friction: about 300 N for a 40 mm bore, in proportion to the bore's circumference
/// (Parker *O-Ring Handbook* ORD 5700, section 5).
pub(crate) fn seal_friction(bore: f64) -> JointFriction {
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
    ram_at(rig, acts, (parent, child), (at, axis), (bore, rod, stroke, hose), 0.0)
}

/// [`ram`] built at `travel` along its stroke rather than retracted: the child's frame sits `travel` along the axis
/// from the parent's, so the slider reads `travel` where it is built and its stops lie `travel` behind and
/// `stroke - travel` ahead. A slider's frames may meet anywhere along its axis (`kn-physics`, `World::add_joint`), so
/// this is the joint's travel origin; the network's cylinder takes its chambers' oil at the travel it first reads.
pub(super) fn ram_at(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    (parent, child): (BodyId, BodyId),
    (at, axis): (DVec3, DVec3),
    (bore, rod, stroke, hose): (f64, f64, f64, f64),
    travel: f64,
) -> Option<()> {
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(stroke)]) };
    let mut desc = rig.desc(kind, parent, child, at, axis)?.with_friction(seal_friction(bore));
    desc.anchor_child += desc.frame_child * DVec3::X * travel;
    let joint = rig.add(parent, child, &desc)?;
    acts.push(Act::cylinder(joint, bore, rod, stroke, hose));
    Some(())
}

/// The carrier frame's walls, m: a welded box girder of 20 mm plate.
const FRAME_WALL: f64 = 0.02;

/// The mass properties of a steel box girder of outer size `size` (its length along x) and walls `wall` thick: the
/// solid of its outline less the solid of its hollow (each axis's moment `m (a² + b²) / 12`; Meriam & Kraige,
/// *Dynamics*, table D/4).
pub(super) fn box_girder(size: DVec3, wall: f64) -> MassProperties {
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

/// The carrier: its frame, a box girder of 20 mm plate, 0.5 m deep and 1.2 m wide (521 kg a metre), as an all-terrain
/// crane's welded box-section frame (it was a solid slab of that outline, 47 t at scale 1 against its girder's 5.2 t),
/// and its outriggers (`outriggers.rs`).
pub(super) fn carrier(rig: &mut Rig<'_>, acts: &mut Vec<Act>, origin: DVec3, length: f64) -> Option<BodyId> {
    let size = DVec3::new(length, 0.5, 1.2);
    let at = Pose::new(origin + DVec3::new(0.0, 1.6, 0.0), DQuat::IDENTITY);
    let frame = BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material::STEEL, at);
    let chassis = rig.world.add_body(&frame.with_mass(box_girder(size, FRAME_WALL))).ok()?;
    rig.world.set_group(chassis, rig.group);
    super::outriggers::outriggers(rig, acts, chassis, origin, length)?;
    Some(chassis)
}

/// The superstructure on its slewing ring (a hinge geared to a motor's pinion), its counterweight and its cab.
pub(super) fn upper(rig: &mut Rig<'_>, acts: &mut Vec<Act>, chassis: BodyId, origin: DVec3) -> Option<BodyId> {
    let o = |x: f64, y: f64, z: f64| origin + DVec3::new(x, y, z);
    let id = DQuat::IDENTITY;
    let upper = rig.part(cuboid(4.0, 0.6, 2.2), Material::ALUMINIUM, o(1.0, 2.15, 0.0), id)?;
    let slew_kind = JointKind::Hinge { limits: None };
    let slew_desc = rig.desc(slew_kind, chassis, upper, o(1.0, 1.85, 0.0), DVec3::Y)?;
    let slew = rig.add(chassis, upper, &slew_desc)?;
    super::superstructure::counterweight(rig, acts, upper, origin)?;
    super::superstructure::cab(rig, acts, upper, origin)?;
    let pinion = rig.part(cylinder(0.15, 0.3), Material::STEEL, o(2.0, 2.15, 0.9), along(DVec3::Y))?;
    let drive = rig.joint(slew_kind, upper, pinion, o(2.0, 2.15, 0.9), DVec3::Y)?;
    // A 100-tooth ring and a 10-tooth pinion: 100 θ_slew + 10 θ_pinion stays constant.
    rig.world.add_coupling(&CouplingDesc { terms: vec![(slew, 100.0), (drive, 10.0)] }).ok()?;
    acts.push(Act::motor(drive, 250.0, 5.0));
    Some(upper)
}

/// The six-section boom on its luffing hinge, five telescoping cylinders, two pinned luffing cylinders, and the
/// tip's sheaves. Returns the last section, the tip, the sheaves (main, auxiliary), the base section, the last
/// section's half depth and the head's jib adapter.
pub(super) fn boom(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    upper: BodyId,
    origin: DVec3,
) -> Option<(BodyId, DVec3, [BodyId; 2], BodyId, f64, BodyId)> {
    let o = |x: f64, y: f64, z: f64| origin + DVec3::new(x, y, z);
    let dir = DVec3::new(libm::cos(BOOM_ANGLE), libm::sin(BOOM_ANGLE), 0.0);
    let up = DVec3::new(-dir.y, dir.x, 0.0);
    // The boom's foot pinned on the deck's top face.
    let pivot = o(2.6, 2.45, 0.0);
    let turn = along(dir);
    let mut prev = upper;
    let mut base = upper;
    let mut scale = 1.0;
    let mut half = 0.3;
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
        half = 0.3 * scale;
        scale *= 0.88;
    }
    let tip = pivot + dir * (SECTION + STEP_OUT * 5.0);
    // The luffing cylinders' barrels pin to the superstructure below and ahead of the hinge, so the boom's weight
    // shortens them and the bottom stop holds it; their pins sit 0.15 m above the deck's underside, so the barrels
    // (0.11 m in radius) turn clear of the carrier below, and their rods pin in lugs welded under the base section,
    // under its width, so they run clear of the sections nested in it.
    for side in [-0.15, 0.15] {
        let foot = pivot + dir * 3.2 - up * 0.3 + DVec3::Z * side;
        let lug = rig.part(cuboid(0.16, 0.12, 0.08), Material::STEEL, foot - up * 0.06, turn)?;
        rig.joint(JointKind::Fixed, base, lug, foot, DVec3::X)?;
        luff_cylinder(rig, acts, (upper, lug), (o(2.9, 2.0, side), foot - up * 0.08))?;
    }
    let (sheaves, adapter) = head_sheaves(rig, prev, (tip, dir, up, half))?;
    Some((prev, tip, sheaves, base, half, adapter))
}

/// A sheave's groove: its width, m, for the 20 mm hoist rope (40 mm across) with 5 mm each side, and its flanges'
/// height above the groove's root and their thickness. A rope sheave's groove holds the rope in its plane: ISO 4309
/// and the usual practice (Feyrer, *Wire Ropes*, 2nd ed., 2015, section 5.4) give a groove radius of 0.53 to 0.55
/// times the rope's diameter, flanges at least 1.5 diameters deep. A flat rim 150 mm wide let the rope's links, spun by
/// friction about their own axes, walk sideways off it.
pub(super) const GROOVE: f64 = 0.05;
pub(super) const FLANGE_DEPTH: f64 = 0.06;
pub(super) const FLANGE_THICKNESS: f64 = 0.02;

/// A grooved sheave of root `radius` centred at `at`, turning about z on `parent`: the groove's root, a flange welded
/// to each side of it, and the flange on `side` (±1 along z) pinned to `parent`, whose plate bears on that flange's
/// face (the sheave's axle, with its hub, through the plate). Returns the groove's root, which the rope runs on.
pub(super) fn sheave(rig: &mut Rig<'_>, parent: BodyId, at: DVec3, radius: f64, side: f64) -> Option<BodyId> {
    let flange = |rig: &mut Rig<'_>, s: f64| {
        let centre = at + DVec3::Z * (s * (GROOVE / 2.0 + FLANGE_THICKNESS / 2.0));
        rig.part(cylinder(radius + FLANGE_DEPTH, FLANGE_THICKNESS), Material::STEEL, centre, along(DVec3::Z))
    };
    let bearing = flange(rig, side)?;
    let face = at + DVec3::Z * (side * (GROOVE / 2.0 + FLANGE_THICKNESS));
    rig.joint(JointKind::Hinge { limits: None }, parent, bearing, face, DVec3::Z)?;
    let root = rig.part(cylinder(radius, GROOVE), Material::STEEL, at, along(DVec3::Z))?;
    rig.joint(JointKind::Fixed, bearing, root, at + DVec3::Z * (side * GROOVE / 2.0), DVec3::Z)?;
    let other = flange(rig, -side)?;
    rig.joint(JointKind::Fixed, root, other, at - DVec3::Z * (side * GROOVE / 2.0), DVec3::Z)?;
    Some(root)
}

/// The boom's head on its last section (`head`, of half depth `half`, its tip at `tip`): two side plates welded on the
/// section's top either side of the main sheave, which turns between them, its flanges clear of the section; and a
/// cross-tube welded to the outer plate carrying the auxiliary sheave beside it; and on the plates' tops, clear of the
/// main sheave, the jib's adapter, a hollow box of 10 mm plate 0.7 m along the boom, 0.8 m deep and 1.1 m across, the
/// jib's feet welded into it. Returns the sheaves (main, auxiliary) and the adapter. The sheaves had been pinned in the
/// air above the section, the main one's flanges 9 cm into it, and the jib's feet welded to nothing 1.2 to 1.9 m above
/// the head (the round 12 review, finding 9).
fn head_sheaves(
    rig: &mut Rig<'_>,
    head: BodyId,
    (tip, dir, up, half): (DVec3, DVec3, DVec3, f64),
) -> Option<([BodyId; 2], BodyId)> {
    let (main_radius, aux_radius) = (0.45, 0.35);
    let lift = half + main_radius + FLANGE_DEPTH + 0.01;
    let inner = GROOVE / 2.0 + FLANGE_THICKNESS;
    // The adapter's underside 1 cm over the main sheave's flanges.
    let adapter_under = lift + main_radius + FLANGE_DEPTH + 0.01;
    let (plate, height) = (0.02, adapter_under - half);
    let turn = along(dir);
    let mut plates = Vec::new();
    for side in [1.0, -1.0] {
        let z = DVec3::Z * (side * (inner + plate / 2.0));
        let at = tip - dir * 0.125 + up * (half + height / 2.0) + z;
        let p = rig.part(cuboid(0.35, height, plate), Material::STEEL, at, turn)?;
        rig.joint(JointKind::Fixed, head, p, tip - dir * 0.125 + up * half + z, DVec3::X)?;
        plates.push(p);
    }
    let outer = *plates.first()?;
    let main = sheave(rig, outer, tip + up * lift, main_radius, 1.0)?;
    // The auxiliary sheave beside it, on a tube from the outer plate's face to its inner flange.
    let (aux_lift, aux_z) = (0.45, 0.45);
    let (from, to) = (inner + plate, aux_z - inner);
    let tube_at = tip + up * aux_lift + DVec3::Z * ((from + to) / 2.0);
    let tube = rig.part(cylinder(0.04, to - from), Material::STEEL, tube_at, along(DVec3::Z))?;
    rig.joint(JointKind::Fixed, outer, tube, tip + up * aux_lift + DVec3::Z * from, DVec3::X)?;
    let aux = sheave(rig, tube, tip + up * aux_lift + DVec3::Z * aux_z, aux_radius, -1.0)?;
    let size = DVec3::new(0.7, 0.8, 1.1);
    let at = Pose::new(tip + up * (adapter_under + size.y / 2.0), turn);
    let desc = BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material::STEEL, at).with_mass(box_girder(size, 0.01));
    let adapter = rig.world.add_body(&desc).ok()?;
    rig.world.set_group(adapter, rig.group);
    for (p, side) in plates.iter().zip([1.0, -1.0]) {
        let on = tip - dir * 0.125 + up * adapter_under + DVec3::Z * (side * (inner + plate / 2.0));
        rig.joint(JointKind::Fixed, *p, adapter, on, DVec3::X)?;
    }
    Some(([main, aux], adapter))
}

/// A cylinder from point `p` on `parent` to point `q` on `child`: a barrel on a cross at `p` ([`base_eye`]), a rod
/// sliding in it (the slider keeps it from turning in the barrel), on a spherical bearing at `q` (closing a loop). At
/// its present length it is `travel` along its `stroke` (0: retracted).
///
/// A hydraulic cylinder's eyes swing on spherical plain bearings (ISO 6982 rod eyes; ISO 12240-1 radial spherical
/// plain bearings), so it pins no plane: its eyes take force along its line and no moment across it. Pinned by hinges
/// both along `pin`, a planar linkage's loop closed with five rows, three of them dependent (out of the linkage's
/// plane, already held by its hinges), which the dense solve found and dropped each substep; with the rod's eye a ball
/// it closes with three, none dependent (the parent's decision, decisions §32).
pub(crate) fn pinned(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    (parent, child): (BodyId, BodyId),
    (p, q, pin): (DVec3, DVec3, DVec3),
    (bore, rod, stroke, hose): (f64, f64, f64, f64),
    travel: f64,
) -> Option<()> {
    let length = (q - p).length();
    let u = (q - p).normalize_or(DVec3::X);
    let turn = along(u);
    let barrel = rig.part(cylinder(bore / 2.0 + 0.01, 0.55 * length), Material::STEEL, p + u * 0.275 * length, turn)?;
    let rod_body = rig.part(cylinder(rod / 2.0, 0.55 * length), Material::STEEL, q - u * 0.275 * length, turn)?;
    base_eye(rig, (parent, barrel), (p, pin, u), rod)?;
    // The slider's frame where barrel and rod overlap, on both.
    ram_at(rig, acts, (barrel, rod_body), (p + u * 0.5 * length, u), (bore, rod, stroke, hose), travel)?;
    rig.joint(JointKind::Ball, rod_body, child, q, u)?;
    Some(())
}

/// What [`pinned`]'s barrel and rod weigh together, kg, for a cylinder of this bore and rod `length` from eye to eye.
pub(crate) fn pinned_mass(bore: f64, rod: f64, length: f64) -> f64 {
    let (barrel, rod) = (0.5 * bore + 0.01, 0.5 * rod);
    Material::STEEL.density.value() * core::f64::consts::PI * (barrel * barrel + rod * rod) * 0.55 * length
}

/// A cylinder's base eye at `p`: its barrel swinging on `parent` both ways across its axis `u` but not turning about
/// it, through a cross of steel the rod's diameter `rod` across, hinged to the parent about `pin` and to the barrel
/// about `u × pin` (a cardan joint). A spherical bearing swings so too, and the cylinder's hoses keep its barrel from
/// turning on it; with balls at both eyes the barrel and rod were free to turn together about their line, held by
/// nothing the scene models, and drifted to 0.08 rad/s in 10 s (decisions §32).
pub(super) fn base_eye(
    rig: &mut Rig<'_>,
    (parent, barrel): (BodyId, BodyId),
    (p, pin, u): (DVec3, DVec3, DVec3),
    rod: f64,
) -> Option<()> {
    let across = u.cross(pin).normalize_or(u.any_orthonormal_vector());
    let cross = rig.part(cuboid(rod, rod, rod), Material::STEEL, p, along(pin))?;
    rig.joint(JointKind::Hinge { limits: None }, parent, cross, p, pin)?;
    rig.joint(JointKind::Hinge { limits: None }, cross, barrel, p, across)?;
    Some(())
}

fn luff_cylinder(rig: &mut Rig<'_>, acts: &mut Vec<Act>, bodies: (BodyId, BodyId), pins: (DVec3, DVec3)) -> Option<()> {
    pinned(rig, acts, bodies, (pins.0, pins.1, DVec3::Z), (0.2, 0.14, 0.4 * (pins.1 - pins.0).length(), 8.0), 0.0)
}
