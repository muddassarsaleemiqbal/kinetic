//! The winches: each a drum on a hinge turned by its hydraulic motor (the hoists' through a planetary gearbox), its
//! rope wound on the drum and, for the main and auxiliary hoists, run over the boom-tip sheaves (`kn-rope`: a rope is
//! straight spans between the rims it touches, each a row of the machine's solve). The main hook carries a load on
//! four slings (three of them close loops); the tag winches each hang a small weight.

use kn_math::{DQuat, DVec3};
use kn_physics::{Anchor, BodyId, CouplingDesc, Drum, Grip, JointKind, Material, RopeDesc, Sense, Sheave};
use kn_units::{Meters, Newtons, Seconds};

use super::frame::Frame;
use super::spec::Act;
use crate::rig::{Rig, along, cuboid, cylinder};

/// A hoist rope's diameter, m.
const HOIST_ROPE: f64 = 0.04;
/// A tag rope's diameter, m.
const TAG_ROPE: f64 = 0.014;

/// A wire rope's axial stiffness `E A` for its diameter `d`: about 58 % of its circle is steel (fill factors of 0.5
/// to 0.6), at a rope modulus of about 100 GPa (80 to 120 GPa as its strands straighten; Feyrer, *Wire Ropes*, 2nd
/// ed., 2015): 73 MN for 40 mm.
fn stiffness(d: f64) -> Newtons {
    Newtons::new(0.58 * core::f64::consts::FRAC_PI_4 * d * d * 1.0e11)
}

/// A wire rope's internal friction as a Kelvin-Voigt retardation time, s: its strands rubbing take a few percent of
/// its strain energy a cycle (Feyrer, *Wire Ropes*, 2nd ed., 2015), a damping ratio `ω τ / 2` of about 1 % at the
/// main hoist's bounce, some 10 rad/s.
const RETARDATION: f64 = 0.002;

/// Standard gravity, m/s² (ISO 80000-3): the ropes are laid at the weight they hang.
const G: f64 = 9.806_65;

/// A hoist: its drum's hinge, its rope over a sheave, from `drum_at` (super's frame, world) with radii.
struct Hoist {
    drum_at: DVec3,
    drum_radius: f64,
    sheave: BodyId,
    sheave_radius: f64,
    /// The rope wound on the drum, m.
    spooled: f64,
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

/// Lays a hoist: its drum and motor; returns its drum and where its rope's free end hangs, under the front of its
/// sheave.
fn hoist(rig: &mut Rig<'_>, acts: &mut Vec<Act>, upper: BodyId, h: &Hoist) -> Option<(BodyId, DVec3)> {
    let drum = rig.part(cylinder(h.drum_radius, 0.8), Material::STEEL, h.drum_at, along(DVec3::Z))?;
    let joint = rig.joint(JointKind::Hinge { limits: None }, upper, drum, h.drum_at, DVec3::Z)?;
    // The motor's rotor beside the drum, turning it through a planetary gearbox of `GEARBOX`:1 (a coupling).
    let rotor_at = h.drum_at + DVec3::Z * h.motor_side;
    let rotor = rig.part(cylinder(0.05, 0.2), Material::STEEL, rotor_at, along(DVec3::Z))?;
    let shaft = rig.joint(JointKind::Hinge { limits: None }, upper, rotor, rotor_at, DVec3::Z)?;
    rig.world.add_coupling(&CouplingDesc { terms: vec![(joint, GEARBOX), (shaft, 1.0)] }).ok()?;
    acts.push(Act::motor(shaft, h.cc / GEARBOX, 6.0));
    let sheave_at = rig.world.pose(h.sheave)?.position;
    let front = sheave_at + DVec3::X * (h.sheave_radius + HOIST_ROPE / 2.0);
    Some((drum, DVec3::new(front.x, h.end_height, front.z)))
}

/// A hoist's rope from its drum over the tops of the drum and its sheave and down to `end` on `hook` (its frame),
/// laid at `hung` kg's weight. Both rims are cylinders along world z, their own axis x; the rope turns clockwise
/// about z over them.
fn hoist_rope(rig: &mut Rig<'_>, h: &Hoist, drum: BodyId, (hook, end): (BodyId, DVec3), hung: f64) -> Option<()> {
    let drum_rim = Drum {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: Meters::new(h.drum_radius + HOIST_ROPE / 2.0),
        width: Meters::new(0.8),
        spooled: Meters::new(h.spooled),
        sense: Sense::Negative,
    };
    let sheave = Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: Meters::new(h.sheave_radius + HOIST_ROPE / 2.0),
        sense: Sense::Negative,
        grip: Grip::Turns,
        turns: 0,
    };
    let desc = RopeDesc {
        start: (drum, Anchor::Drum(drum_rim)),
        sheaves: vec![(h.sheave, sheave)],
        end: (hook, end),
        diameter: Meters::new(HOIST_ROPE),
        stiffness: stiffness(HOIST_ROPE),
        retardation: Seconds::new(RETARDATION),
        tension: Newtons::new(hung * G),
    };
    rig.world.add_rope(&desc).ok()?;
    Some(())
}

/// The main and auxiliary hoists, the hook block and its slung load.
pub(super) fn hoists(rig: &mut Rig<'_>, acts: &mut Vec<Act>, frame: &Frame, sheaves: [BodyId; 2]) -> Option<BodyId> {
    let o = |x: f64, y: f64, z: f64| frame.origin + DVec3::new(x, y, z);
    let main = Hoist {
        drum_at: o(0.6, 3.0, 0.0),
        drum_radius: 0.35,
        sheave: *sheaves.first()?,
        sheave_radius: 0.45,
        // Two layers' worth on a 0.8 m drum: 20 turns a layer of 40 mm rope.
        spooled: 80.0,
        // 12 L a drum revolution: the 4.6 t load and its hook on a 0.37 m lay hold at about 95 bar, well under the
        // relief's 160 bar and the counterbalance valves' 210 bar.
        cc: 12000.0,
        // The load's underside 1.5 m off the ground.
        end_height: frame.origin.y + 3.6,
        motor_side: -0.6,
    };
    let (drum, end) = hoist(rig, acts, frame.upper, &main)?;
    let (hook, hung) = hook_and_load(rig, end)?;
    hoist_rope(rig, &main, drum, (hook, DVec3::Y * 0.25), hung)?;
    let aux = Hoist {
        drum_at: o(1.3, 3.0, 0.45),
        drum_radius: 0.3,
        sheave: *sheaves.get(1)?,
        sheave_radius: 0.35,
        spooled: 60.0,
        cc: 3000.0,
        end_height: frame.origin.y + 4.5,
        motor_side: 0.6,
    };
    let (drum, end) = hoist(rig, acts, frame.upper, &aux)?;
    // An overhaul weight, 1.2 t of steel: a crane's auxiliary line carries a ball heavy enough to pull its rope off
    // the drum against the rope's own drum-side span; it holds at about 90 bar.
    let ball = rig.loose(cuboid(0.5, 0.6, 0.5), Material::STEEL, end - DVec3::Y * 0.3, DQuat::IDENTITY)?;
    let ball_kg = 0.5 * 0.6 * 0.5 * Material::STEEL.density.value();
    hoist_rope(rig, &aux, drum, (ball, DVec3::Y * 0.3), ball_kg)?;
    Some(hook)
}

/// The hook block under the rope's end and a concrete load on a four-leg chain sling, each leg its links of 22 mm
/// grade 8 chain, 66 mm a link (EN 818-2; 9.7 kg/m; a steel capsule of 20 mm radius at that pitch is 13.9 kg/m, its
/// hemispherical caps adding 41 % to its cylinder, so the sling is 43 % heavier than the chain: noted, decisions §25); the
/// first leg carries the load into the tree, the other three close loops on it. Returns the hook and the mass hung from the
/// rope, kg.
fn hook_and_load(rig: &mut Rig<'_>, end: DVec3) -> Option<(BodyId, f64)> {
    let id = DQuat::IDENTITY;
    let hook = rig.loose(cuboid(0.4, 0.5, 0.3), Material::STEEL, end - DVec3::Y * 0.25, id)?;
    let under = end - DVec3::Y * 0.5;
    let load_top = under - DVec3::Y * 0.8;
    let load = rig.loose(cuboid(2.0, 0.8, 1.2), Material::CONCRETE, load_top - DVec3::Y * 0.4, id)?;
    let corners = [(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)];
    let mut links = 0_u32;
    let mut link = crate::rig::capsule(0.02, CHAIN_PITCH);
    for (x, z) in corners {
        let bottom = load_top + DVec3::new(x, 0.0, z);
        let top = under + DVec3::new(x * 0.1, 0.0, z * 0.1);
        // Whole links: a leg of 1.224 m is 19.
        let count = libm::round((bottom - top).length() / CHAIN_PITCH).clamp(1.0, 100.0);
        let pitch = (bottom - top).length() / count;
        link = crate::rig::capsule(0.02, pitch);
        let mut prev = hook;
        let mut at = top;
        for k in 1..=whole_links(count) {
            links += 1;
            let next = top + (bottom - top) * (f64::from(k) / count);
            let body = rig.loose(link, Material::STEEL, (at + next) * 0.5, along(next - at))?;
            rig.joint(JointKind::Ball, prev, body, at, next - at)?;
            prev = body;
            at = next;
        }
        // The first sling brings the load into the tree; the others close loops on it.
        rig.joint(JointKind::Ball, prev, load, bottom, DVec3::Y)?;
    }
    let kg = |s: kn_physics::Shape, m: Material| s.volume().value() * m.density.value();
    let hung = kg(cuboid(0.4, 0.5, 0.3), Material::STEEL)
        + kg(cuboid(2.0, 0.8, 1.2), Material::CONCRETE)
        + f64::from(links) * kg(link, Material::STEEL);
    Some((hook, hung))
}

/// A leg's whole links, its length over the pitch rounded up (1 to 100).
fn whole_links(count: f64) -> u32 {
    (1..=100_u32).find(|&n| f64::from(n) >= count).unwrap_or(100)
}

/// A chain sling's link pitch, m (22 mm chain: 3 diameters).
const CHAIN_PITCH: f64 = 0.066;

/// `count` tag winches along the carrier's left side, each a small drum hanging a weight on its rope.
pub(super) fn tags(rig: &mut Rig<'_>, acts: &mut Vec<Act>, frame: &Frame, count: usize) -> Option<()> {
    // Clear of the outriggers' beams at each end.
    let spacing = (frame.length - 2.4) / f64::from(u32::try_from(count.max(1)).ok()?);
    let side = 0.15;
    let weight_kg = side * side * side * Material::STEEL.density.value();
    for n in 0..count {
        let x = -frame.length / 2.0 + 1.2 + spacing * (f64::from(u32::try_from(n).ok()?) + 0.5);
        let at = frame.origin + DVec3::new(x, 2.1, -1.25);
        let drum = rig.part(cylinder(0.12, 0.25), Material::STEEL, at, DQuat::IDENTITY)?;
        let joint = rig.joint(JointKind::Hinge { limits: None }, frame.chassis, drum, at, DVec3::X)?;
        acts.push(Act::motor(joint, 20.0, 4.0));
        // The rope leaves the drum's outer side (−z) straight down, 1.4 m to the weight's top.
        let start = at - DVec3::Z * (0.12 + TAG_ROPE / 2.0);
        let end = start - DVec3::Y * 1.4;
        let weight =
            rig.loose(cuboid(side, side, side), Material::STEEL, end - DVec3::Y * side / 2.0, DQuat::IDENTITY)?;
        let rim = Drum {
            centre: DVec3::ZERO,
            axis: DVec3::X,
            radius: Meters::new(0.12 + TAG_ROPE / 2.0),
            width: Meters::new(0.25),
            spooled: Meters::new(10.0),
            // Down the drum's −z side, about +x: clockwise.
            sense: Sense::Negative,
        };
        let desc = RopeDesc {
            start: (drum, Anchor::Drum(rim)),
            sheaves: Vec::new(),
            end: (weight, DVec3::Y * side / 2.0),
            diameter: Meters::new(TAG_ROPE),
            stiffness: stiffness(TAG_ROPE),
            retardation: Seconds::new(RETARDATION),
            tension: Newtons::new(weight_kg * G),
        };
        rig.world.add_rope(&desc).ok()?;
    }
    Some(())
}
