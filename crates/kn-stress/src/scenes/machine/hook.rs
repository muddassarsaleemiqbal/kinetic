//! The main hook block and its slung load. The block hangs in a bight of the hoist rope, which comes down from the
//! boom-tip sheave, passes under the block's sheave and goes back up to its dead end under the boom head: two falls,
//! as a crane reeves its hook for loads up to twice one rope's pull (Feyrer, *Wire Ropes*, 2nd ed., 2015, section 9:
//! reeving). The block is a yoke with a side plate welded either side of its sheave; the hook turns under the yoke on
//! its swivel (a hinge about the vertical) and carries a concrete load on a four-leg chain sling.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, JointKind, Material};

use super::frame::{FLANGE_THICKNESS, GROOVE, sheave};
use crate::rig::{Rig, along, cuboid};

/// The block's sheave's groove root radius, m: the boom-tip sheave's, so both falls hang plumb.
pub(super) const BLOCK_SHEAVE: f64 = 0.45;
/// The side plates' thickness, m, and the gap between the free side's plate and the sheave's flange. The other plate
/// bears on its flange, the sheave's axle through it (`frame::sheave`); the block's parts are loose and collide, so the
/// free side keeps its gap and the turning sheave rubs on nothing.
const PLATE: f64 = 0.03;
const PLATE_GAP: f64 = 0.03;

/// The hook block with its sheave's centre at `centre`: returns the sheave, the hook and the mass hung from the rope's
/// falls, kg.
pub(super) fn block(rig: &mut Rig<'_>, centre: DVec3) -> Option<(BodyId, BodyId, f64)> {
    let id = DQuat::IDENTITY;
    let reach = BLOCK_SHEAVE + super::frame::FLANGE_DEPTH;
    // The yoke under the sheave, the plates either side of it reaching up past its axle.
    let yoke_at = centre - DVec3::Y * (reach + 0.05 + 0.15);
    let yoke = rig.loose(cuboid(0.5, 0.3, 0.3), Material::STEEL, yoke_at, id)?;
    let plate_z =
        |side: f64| side * (GROOVE / 2.0 + FLANGE_THICKNESS + PLATE / 2.0) - PLATE_GAP * f64::from(side < 0.0);
    let plate_height = 2.0 * reach + 0.2 + 0.05;
    let (mut plates_kg, mut bearing) = (0.0, yoke);
    for side in [-1.0, 1.0] {
        let at = DVec3::new(centre.x, yoke_at.y + 0.15 + plate_height / 2.0 - 0.1, centre.z + plate_z(side));
        let shape = cuboid(2.0 * reach + 0.1, plate_height, PLATE);
        let plate = rig.loose(shape, Material::STEEL, at, id)?;
        rig.joint(JointKind::Fixed, yoke, plate, DVec3::new(at.x, yoke_at.y + 0.15, at.z), DVec3::X)?;
        plates_kg += shape.volume().value() * Material::STEEL.density.value();
        bearing = plate;
    }
    // The sheave on its axle through the plates, turning about z on the yoke's welded part.
    let wheel = sheave(rig, bearing, centre, BLOCK_SHEAVE, 1.0)?;
    // The hook under the yoke on its swivel's thrust bearing.
    let hook_at = yoke_at - DVec3::Y * 0.35;
    let hook = rig.loose(cuboid(0.3, 0.4, 0.2), Material::STEEL, hook_at, id)?;
    rig.joint(JointKind::Hinge { limits: None }, yoke, hook, yoke_at - DVec3::Y * 0.15, DVec3::Y)?;
    let (load_kg, links_kg) = load(rig, hook, hook_at - DVec3::Y * 0.2)?;
    let kg = |s: kn_physics::Shape| s.volume().value() * Material::STEEL.density.value();
    let sheave_kg =
        kg(crate::rig::cylinder(BLOCK_SHEAVE, GROOVE)) + 2.0 * kg(crate::rig::cylinder(reach, FLANGE_THICKNESS));
    let hung = kg(cuboid(0.5, 0.3, 0.3)) + plates_kg + sheave_kg + kg(cuboid(0.3, 0.4, 0.2)) + load_kg + links_kg;
    Some((wheel, hook, hung))
}

/// A concrete load on a four-leg chain sling under `under` on `hook`, each leg its links of 22 mm grade 8 chain, 66
/// mm a link (EN 818-2; 9.7 kg/m; a steel capsule of 20 mm radius at that pitch is 13.9 kg/m, its hemispherical caps
/// adding 41 % to its cylinder, so the sling is 43 % heavier than the chain: noted, decisions §25); the first leg
/// carries the load into the tree, the other three close loops on it. Returns the load's mass and the links', kg.
fn load(rig: &mut Rig<'_>, hook: BodyId, under: DVec3) -> Option<(f64, f64)> {
    let id = DQuat::IDENTITY;
    let load_top = under - DVec3::Y * 0.8;
    let shape = cuboid(2.0, 0.8, 1.2);
    let load = rig.loose(shape, Material::CONCRETE, load_top - DVec3::Y * 0.4, id)?;
    let corners = [(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)];
    let mut links_kg = 0.0;
    for (x, z) in corners {
        let bottom = load_top + DVec3::new(x, 0.0, z);
        let top = under + DVec3::new(x * 0.1, 0.0, z * 0.1);
        // Whole links: a leg of 1.224 m is 19.
        let count = libm::round((bottom - top).length() / CHAIN_PITCH).clamp(1.0, 100.0);
        let pitch = (bottom - top).length() / count;
        let link = crate::rig::capsule(0.02, pitch);
        let mut prev = hook;
        let mut at = top;
        for k in 1..=whole_links(count) {
            let next = top + (bottom - top) * (f64::from(k) / count);
            let body = rig.loose(link, Material::STEEL, (at + next) * 0.5, along(next - at))?;
            rig.joint(JointKind::Ball, prev, body, at, next - at)?;
            links_kg += link.volume().value() * Material::STEEL.density.value();
            prev = body;
            at = next;
        }
        // The first sling brings the load into the tree; the others close loops on it.
        rig.joint(JointKind::Ball, prev, load, bottom, DVec3::Y)?;
    }
    Some((shape.volume().value() * Material::CONCRETE.density.value(), links_kg))
}

/// A leg's whole links, its length over the pitch rounded up (1 to 100).
fn whole_links(count: f64) -> u32 {
    (1..=100_u32).find(|&n| f64::from(n) >= count).unwrap_or(100)
}

/// A chain sling's link pitch, m (22 mm chain: 3 diameters).
const CHAIN_PITCH: f64 = 0.066;
