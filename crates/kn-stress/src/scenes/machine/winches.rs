//! The winches: each a drum on a hinge turned by its hydraulic motor (the hoists' through a planetary gearbox), its
//! rope laid over the drum and, for the main and auxiliary hoists, over the boom-tip sheaves. The main hook carries a
//! load on four slings (three of them close loops); the tag winches each hang a small weight.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, CouplingDesc, JointKind, Material};

use super::frame::{Frame, ROPE_CLEAR};
use super::rope::{arc, lay, over_tops};
use super::spec::Act;
use crate::rig::{Rig, along, cuboid, cylinder};

/// A hoist rope's links' radius, m (their pitch is the rope's length over their count).
const HOIST_RADIUS: f64 = 0.02;
/// A tag rope's links.
const TAG_PITCH: f64 = 0.02;
const TAG_RADIUS: f64 = 0.007;

/// A hoist: its drum's hinge, its rope over a sheave, from `drum_at` (super's frame, world) with radii.
struct Hoist {
    drum_at: DVec3,
    drum_radius: f64,
    sheave_at: DVec3,
    sheave_radius: f64,
    links: usize,
    cc: f64,
    /// Where the rope's free end hangs, m above the machine's origin.
    end_height: f64,
    /// Where the motor sits beside the drum, along z from its centre, m.
    motor_side: f64,
}

/// A hoist's planetary gearbox ratio: a crane winch's motor turns its drum through a reduction of 20:1 to 60:1, so a
/// motor of a few hundred cc a revolution gives the drum thousands (Rexroth GFT winch gearboxes; Liebherr's hoist
/// winches). Its motor's displacement is the hoist's own over this.
const GEARBOX: f64 = 30.0;

/// Lays a hoist: its drum and motor, its rope over its sheave; returns the rope's free end and last link.
fn hoist(rig: &mut Rig<'_>, acts: &mut Vec<Act>, upper: BodyId, h: &Hoist) -> Option<(BodyId, DVec3)> {
    let drum = rig.part(cylinder(h.drum_radius, 0.8), Material::STEEL, h.drum_at, along(DVec3::Z))?;
    let joint = rig.joint(JointKind::Hinge { limits: None }, upper, drum, h.drum_at, DVec3::Z)?;
    // The motor's rotor beside the drum, turning it through a planetary gearbox of `GEARBOX`:1 (a coupling).
    let rotor_at = h.drum_at + DVec3::Z * h.motor_side;
    let rotor = rig.part(cylinder(0.05, 0.2), Material::STEEL, rotor_at, along(DVec3::Z))?;
    let shaft = rig.joint(JointKind::Hinge { limits: None }, upper, rotor, rotor_at, DVec3::Z)?;
    rig.world.add_coupling(&CouplingDesc { terms: vec![(joint, GEARBOX), (shaft, 1.0)] }).ok()?;
    acts.push(Act::motor(shaft, h.cc / GEARBOX, 6.0));
    let (ra, rb) = (h.drum_radius + ROPE_CLEAR, h.sheave_radius + ROPE_CLEAR);
    let (t1, _, angle) = over_tops(h.drum_at, ra, h.sheave_at, rb);
    let mut path = vec![t1];
    path.extend(arc(h.sheave_at, rb, angle, 0.0));
    let front = h.sheave_at + DVec3::X * rb;
    path.push(DVec3::new(front.x, h.end_height, front.z));
    // The links share the path's whole length, so the rope ends where it should hang.
    let length: f64 = path
        .windows(2)
        .filter_map(|w| match w {
            &[a, b] => Some((b - a).length()),
            _ => None,
        })
        .sum();
    let pitch = length / f64::from(u32::try_from(h.links).ok()?);
    let rope = lay(rig, drum, &path, (h.links, pitch, HOIST_RADIUS))?;
    Some((*rope.links.last()?, rope.end))
}

/// The main and auxiliary hoists, the hook block and its slung load.
pub(super) fn hoists(rig: &mut Rig<'_>, acts: &mut Vec<Act>, frame: &Frame, sheaves: [BodyId; 2]) -> Option<()> {
    let o = |x: f64, y: f64, z: f64| frame.origin + DVec3::new(x, y, z);
    let main = Hoist {
        drum_at: o(0.6, 3.0, 0.0),
        drum_radius: 0.35,
        sheave_at: rig.world.pose(*sheaves.first()?)?.position,
        sheave_radius: 0.45,
        links: 200,
        // 12 L a drum revolution: the 4.6 t load and its hook on a 0.36 m lay hold at about 95 bar, well under the
        // relief's 160 bar and the counterbalance valves' 210 bar (at 6 L they needed 190 bar and paid out).
        cc: 12000.0,
        // The load's underside 1.5 m off the ground.
        end_height: frame.origin.y + 3.6,
        motor_side: -0.6,
    };
    let (last, end) = hoist(rig, acts, frame.upper, &main)?;
    hook_and_load(rig, last, end)?;
    let aux = Hoist {
        drum_at: o(1.3, 3.0, 0.45),
        drum_radius: 0.3,
        sheave_at: rig.world.pose(*sheaves.get(1)?)?.position,
        sheave_radius: 0.35,
        links: 130,
        cc: 3000.0,
        end_height: frame.origin.y + 4.5,
        motor_side: 0.6,
    };
    let (last, end) = hoist(rig, acts, frame.upper, &aux)?;
    // An overhaul weight, 1.2 t of steel: the rope's own drum-side span (40 mm, 9.9 kg/m over 15 m) pulls rope over
    // the sheave until its sag balances the hook's side, and a 118 kg hook was hauled 1.6 m up by it. A crane's
    // auxiliary line carries a ball heavy enough to overhaul its rope for that reason; it holds at about 90 bar.
    let hook = rig.loose(cuboid(0.5, 0.6, 0.5), Material::STEEL, end - DVec3::Y * 0.3, DQuat::IDENTITY)?;
    rig.joint(JointKind::Ball, last, hook, end, DVec3::Y)?;
    Some(())
}

/// The hook block under the rope's end and a concrete load on four slings of four links each; the first sling
/// carries the load into the tree, the other three close loops on it.
fn hook_and_load(rig: &mut Rig<'_>, last: BodyId, end: DVec3) -> Option<()> {
    let id = DQuat::IDENTITY;
    let hook = rig.loose(cuboid(0.4, 0.5, 0.3), Material::STEEL, end - DVec3::Y * 0.25, id)?;
    rig.joint(JointKind::Ball, last, hook, end, DVec3::Y)?;
    let under = end - DVec3::Y * 0.5;
    let load_top = under - DVec3::Y * 0.8;
    let load = rig.loose(cuboid(2.0, 0.8, 1.2), Material::CONCRETE, load_top - DVec3::Y * 0.4, id)?;
    let corners = [(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)];
    for (x, z) in corners {
        let bottom = load_top + DVec3::new(x, 0.0, z);
        let top = under + DVec3::new(x * 0.1, 0.0, z * 0.1);
        let mut prev = hook;
        let mut at = top;
        for k in 1..=4_u32 {
            let next = top + (bottom - top) * (f64::from(k) / 4.0);
            let link =
                rig.loose(crate::rig::capsule(0.015, 0.16), Material::STEEL, (at + next) * 0.5, along(next - at))?;
            rig.joint(JointKind::Ball, prev, link, at, next - at)?;
            prev = link;
            at = next;
        }
        // The first sling brings the load into the tree; the others close loops on it.
        rig.joint(JointKind::Ball, prev, load, bottom, DVec3::Y)?;
    }
    Some(())
}

/// `count` tag winches along the carrier's left side, each a small drum hanging a weight on its rope.
pub(super) fn tags(rig: &mut Rig<'_>, acts: &mut Vec<Act>, frame: &Frame, count: usize) -> Option<()> {
    // Clear of the outriggers' beams at each end.
    let spacing = (frame.length - 2.4) / f64::from(u32::try_from(count.max(1)).ok()?);
    for n in 0..count {
        let x = -frame.length / 2.0 + 1.2 + spacing * (f64::from(u32::try_from(n).ok()?) + 0.5);
        let at = frame.origin + DVec3::new(x, 2.1, -1.25);
        let drum = rig.part(cylinder(0.12, 0.25), Material::STEEL, at, DQuat::IDENTITY)?;
        let joint = rig.joint(JointKind::Hinge { limits: None }, frame.chassis, drum, at, DVec3::X)?;
        acts.push(Act::motor(joint, 20.0, 4.0));
        let start = at - DVec3::Z * (0.12 + TAG_RADIUS + 0.005);
        let path = [start, start - DVec3::Y * 3.0];
        let rope = lay(rig, drum, &path, (70, TAG_PITCH, TAG_RADIUS))?;
        let weight_at = rope.end - DVec3::Y * 0.075;
        let weight = rig.loose(cuboid(0.15, 0.15, 0.15), Material::STEEL, weight_at, DQuat::IDENTITY)?;
        rig.joint(JointKind::Ball, *rope.links.last()?, weight, rope.end, DVec3::Y)?;
    }
    Some(())
}
