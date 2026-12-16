//! The winches: each a drum on a hinge turned by its hydraulic motor (the hoists' through a planetary gearbox), its
//! rope wound on the drum and, for the main and auxiliary hoists, run over the boom-tip sheaves (`kn-rope`: a rope is
//! straight spans between the rims it touches, each a row of the machine's solve). The main rope is reeved in two falls
//! through the hook block (`hook.rs`); the auxiliary rope hangs an overhaul ball.

use kn_math::{DQuat, DVec3};
use kn_physics::{Anchor, BodyId, CouplingDesc, Drum, Grip, JointKind, Material, RopeDesc, Sense, Sheave};
use kn_units::{Meters, Newtons, Seconds};

use super::frame::Frame;
use super::spec::Act;
use crate::rig::{Rig, along, cuboid, cylinder};

/// A hoist rope's diameter, m.
const HOIST_ROPE: f64 = 0.04;

/// A wire rope's axial stiffness `E A` for its diameter `d`: about 58 % of its circle is steel (fill factors of 0.5
/// to 0.6), at a rope modulus of about 100 GPa (80 to 120 GPa as its strands straighten; Feyrer, *Wire Ropes*, 2nd
/// ed., 2015): 73 MN for 40 mm.
fn stiffness(d: f64) -> Newtons {
    Newtons::new(0.58 * core::f64::consts::FRAC_PI_4 * d * d * 1.0e11)
}

/// A wire rope's mass a metre for its diameter `d`: the same 58 % of its circle in steel as [`stiffness`], at steel's
/// density (the strands' lay adds a few percent more, left out; Feyrer, *Wire Ropes*, 2nd ed., 2015): 5.7 kg/m for
/// 40 mm, so the main hoist's free rope, 24 m, weighs about 140 kg against its 5 t block and load (#64).
fn mass(d: f64) -> kn_units::KilogramsPerMeter {
    kn_units::KilogramsPerMeter::new(0.58 * core::f64::consts::FRAC_PI_4 * d * d * Material::STEEL.density.value())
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
    // Two bearing pedestals welded on the deck's top (y 2.45 above the frame's origin), one at each end of the 0.8 m
    // drum, 0.1 m thick: the drum turns on the far one's face, the motor's rotor on the near one's other face.
    let s = h.motor_side.signum();
    let deck = h.drum_at.y - 0.55;
    let pedestal = |rig: &mut Rig<'_>, z: f64| -> Option<BodyId> {
        let top = h.drum_at.y + 0.1;
        let at = DVec3::new(h.drum_at.x, (deck + top) / 2.0, h.drum_at.z + z);
        let p = rig.part(cuboid(0.3, top - deck, 0.1), Material::STEEL, at, DQuat::IDENTITY)?;
        rig.joint(JointKind::Fixed, upper, p, DVec3::new(at.x, deck, at.z), DVec3::X)?;
        Some(p)
    };
    let (far, near) = (pedestal(rig, -s * 0.45)?, pedestal(rig, s * 0.45)?);
    let drum = rig.part(cylinder(h.drum_radius, 0.8), Material::STEEL, h.drum_at, along(DVec3::Z))?;
    let joint = rig.joint(JointKind::Hinge { limits: None }, far, drum, h.drum_at - DVec3::Z * (s * 0.4), DVec3::Z)?;
    // The motor's rotor beyond the near pedestal, turning the drum through a planetary gearbox of `GEARBOX`:1 (a
    // coupling).
    let rotor_at = h.drum_at + DVec3::Z * h.motor_side;
    let rotor = rig.part(cylinder(0.05, 0.2), Material::STEEL, rotor_at, along(DVec3::Z))?;
    let shaft =
        rig.joint(JointKind::Hinge { limits: None }, near, rotor, h.drum_at + DVec3::Z * (s * 0.5), DVec3::Z)?;
    rig.world.add_coupling(&CouplingDesc { terms: vec![(joint, GEARBOX), (shaft, 1.0)] }).ok()?;
    acts.push(Act::motor(shaft, h.cc / GEARBOX, 6.0));
    let sheave_at = rig.world.pose(h.sheave)?.position;
    let front = sheave_at + DVec3::X * (h.sheave_radius + HOIST_ROPE / 2.0);
    Some((drum, DVec3::new(front.x, h.end_height, front.z)))
}

/// A rim the rope runs over on a sheave body built along z (its own axis x), turning clockwise about z, in a groove of
/// root `radius`.
fn rim(radius: f64) -> Sheave {
    Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: Meters::new(radius + HOIST_ROPE / 2.0),
        sense: Sense::Negative,
        grip: Grip::Turns,
        turns: 0,
    }
}

/// A hoist's rope from its drum over the tops of the drum and its sheave, then over `more` rims, to `end` on a body
/// (its frame), laid at `pull` newtons. The drum is a cylinder along world z, its own axis x; the rope turns clockwise
/// about z over it.
fn hoist_rope(
    rig: &mut Rig<'_>,
    h: &Hoist,
    drum: BodyId,
    more: &[(BodyId, f64)],
    end: (BodyId, DVec3),
    pull: f64,
) -> Option<()> {
    let drum_rim = Drum {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: Meters::new(h.drum_radius + HOIST_ROPE / 2.0),
        width: Meters::new(0.8),
        spooled: Meters::new(h.spooled),
        sense: Sense::Negative,
    };
    let mut sheaves = vec![(h.sheave, rim(h.sheave_radius))];
    sheaves.extend(more.iter().map(|&(body, radius)| (body, rim(radius))));
    let desc = RopeDesc {
        start: (drum, Anchor::Drum(drum_rim)),
        sheaves,
        end,
        diameter: Meters::new(HOIST_ROPE),
        mass: mass(HOIST_ROPE),
        stiffness: stiffness(HOIST_ROPE),
        retardation: Seconds::new(RETARDATION),
        tension: Newtons::new(pull),
    };
    rig.world.add_rope(&desc).ok()?;
    Some(())
}

/// The main and auxiliary hoists, the hook block and its slung load; `head` is the boom's last section, whose tip is
/// `tip` and whose half depth is `half`.
pub(super) fn hoists(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    frame: &Frame,
    sheaves: [BodyId; 2],
    (head, tip, half): (BodyId, DVec3, f64),
) -> Option<BodyId> {
    let o = |x: f64, y: f64, z: f64| frame.origin + DVec3::new(x, y, z);
    let main = Hoist {
        drum_at: o(0.6, 3.0, 0.0),
        drum_radius: 0.35,
        sheave: *sheaves.first()?,
        sheave_radius: 0.45,
        // Two layers' worth on a 0.8 m drum: 20 turns a layer of 40 mm rope.
        spooled: 80.0,
        // 12 L a drum revolution: the 4.6 t load and its hook on two falls, a 0.37 m lay, hold at about 50 bar, well
        // under the relief's 160 bar and the counterbalance valves' 210 bar.
        cc: 12000.0,
        // The block's sheave 4.9 m up: the load's underside 2 m off the ground.
        end_height: frame.origin.y + 4.9,
        motor_side: -0.6,
    };
    let (drum, _) = hoist(rig, acts, frame.upper, &main)?;
    // The block's sheave hangs plumb under the tip's, the rope's second fall rising behind it to its dead end on a lug
    // under the head, where the head's underside is above that fall.
    let over = rig.world.pose(main.sheave)?.position;
    let (wheel, hook, hung) = super::hook::block(rig, DVec3::new(over.x, main.end_height, over.z))?;
    let fall = over.x - (super::hook::BLOCK_SHEAVE + HOIST_ROPE / 2.0);
    let dir = DVec3::new(libm::cos(super::frame::BOOM_ANGLE), libm::sin(super::frame::BOOM_ANGLE), 0.0);
    let under = tip.y + (fall - tip.x) * dir.y / dir.x - half / dir.x;
    let dead = DVec3::new(fall, under, over.z);
    let local = rig.world.pose(head)?.inverse().transform_point(dead);
    hoist_rope(rig, &main, drum, &[(wheel, super::hook::BLOCK_SHEAVE)], (head, local), hung * G / 2.0)?;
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
    hoist_rope(rig, &aux, drum, &[], (ball, DVec3::Y * 0.3), ball_kg * G)?;
    Some(hook)
}
