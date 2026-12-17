//! A rope's known limits closed (#64, decisions §22): its own weight, a rim it no longer wraps leaving its path, and a
//! hook block hoisted into its boom head (two-blocking).

use super::sixtieth;
use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use crate::{Anchor, BodyDesc, BodyId, Drive, Drum, JointId, JointKind, Material, Pose, RopeDesc, Sense, Shape, World};

/// A 40 mm wire rope's `E A` (as `ropes.rs`) and diameter.
const EA: f64 = 7.3e7;
const D: f64 = 0.04;

pub(super) fn fixed(w: &mut World, at: DVec3) -> BodyId {
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A steel block of `kg`.
pub(super) fn block(w: &mut World, at: DVec3, kg: f64) -> BodyId {
    let side = (kg / Material::STEEL.density.value()).cbrt();
    w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A winch drum, a 0.8 m steel cylinder of 0.35 m about z at `at` on a hinge to a fixed base: the drum, its hinge and
/// its rope's centreline radius.
pub(super) fn winch(w: &mut World, at: DVec3) -> (BodyId, JointId, f64) {
    let base = fixed(w, at + DVec3::new(0.0, 0.0, 0.6));
    let shape = Shape::Cylinder { half_length: Meters::new(0.4), radius: Meters::new(0.35) };
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let drum = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, turn))).unwrap();
    let pose = w.pose(base).unwrap();
    let mut desc = crate::JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pose.inverse().transform_point(at);
    desc.frame_parent = pose.rotation.inverse() * turn;
    desc.frame_child = DQuat::IDENTITY;
    let hinge = w.add_joint(base, drum, &desc).unwrap();
    (drum, hinge, 0.35 + D / 2.0)
}

/// A rope wound on `drum` (its body turned from x to z, as [`winch`] lays it) to `end`, with `spooled` metres on the
/// drum, `kg_m` a metre, laid at `tension`, its retardation `tau`.
pub(super) fn wound(drum: BodyId, spooled: f64, end: BodyId, kg_m: f64, tension: f64, tau: f64) -> RopeDesc {
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let rim = Drum {
        centre: DVec3::ZERO,
        axis: turn.inverse() * DVec3::Z,
        radius: Meters::new(0.35 + D / 2.0),
        width: Meters::new(0.8),
        spooled: Meters::new(spooled),
        sense: Sense::Negative,
    };
    RopeDesc {
        start: (drum, Anchor::Drum(rim)),
        sheaves: Vec::new(),
        end: (end, DVec3::ZERO),
        diameter: Meters::new(D),
        mass: KilogramsPerMeter::new(kg_m),
        stiffness: Newtons::new(EA),
        retardation: Seconds::new(tau),
        tension: Newtons::new(tension),
    }
}

/// A 13 t hook hung 26 m under a held drum on a rope of 5 kg/m: 130 kg of rope, a hundredth of the hook. The rope's
/// tension at the drum is the hook's weight and the rope's, 1 % higher than at the hook (a catenary's tension grows
/// by its weight a metre times the height; Irvine, *Cable Structures*, 1981, chapter 2), read from the drum's hinge,
/// which carries the drum, the rope and the hook. The rope's tension at the hook stays its weight, so the hook hangs
/// still. Damped hard (`τ` = 0.05 s) to settle; averaged over the last half second of three. Tolerances: the 1 %
/// within 0.05 %, the hook's within 0.1 %.
#[test]
fn a_heavy_ropes_tension_is_higher_at_the_drum_by_its_weight() {
    let mut w = World::default();
    let g = w.settings().g().value();
    let drum_at = DVec3::new(0.0, 30.0, 0.0);
    let (drum, hinge, r) = winch(&mut w, drum_at);
    // Held by a stiff drive at zero rate: it creeps by its tension's torque over the damping, under 0.1 mm in 3 s.
    w.set_joint_drive(
        hinge,
        Drive::Torque { torque: NewtonMeters::new(0.0), damping: NewtonMeterSecondsPerRadian::new(1e10) },
    );
    let (hook_kg, rope_kg_m, fall) = (13_000.0, 5.0, 26.0);
    let hook = block(&mut w, drum_at + DVec3::new(r, -fall, 0.0), hook_kg);
    let id = w.add_rope(&wound(drum, 40.0, hook, rope_kg_m, (hook_kg + rope_kg_m * fall / 2.0) * g, 0.05)).unwrap();
    let drum_kg = Material::STEEL.density.value() * core::f64::consts::PI * 0.35 * 0.35 * 0.8;
    let (mut at_drum, mut at_hook, mut read_drum) = (0.0, 0.0, 0.0);
    let frames = 180;
    for n in 0..frames {
        // Kept awake, so the tensions read are the settled solve's: held still by its drive, the drum would fall
        // asleep once within the sleep range, with its loads as they stood then.
        w.wake(hook);
        sixtieth(&mut w);
        if n >= frames - 30 {
            // The hinge carries the drum's weight and the rope's pull at the drum.
            let carried = w.joint_load(hinge).unwrap().force.length() - drum_kg * g;
            at_drum += carried / 30.0;
            let [top, bottom] = w.rope_end_tensions(id, 0).unwrap();
            read_drum += top.value() / 30.0;
            at_hook += bottom.value() / 30.0;
        }
    }
    let weight = hook_kg * g;
    let higher = at_drum / weight - 1.0;
    assert!((higher - 0.01).abs() < 5e-4, "the drum carries {at_drum} N, {higher} above the hook's weight");
    assert!(
        (read_drum / at_hook - 1.01).abs() < 5e-4,
        "the rope reads {read_drum} N at the drum, {at_hook} N at the hook"
    );
    assert!((at_hook / weight - 1.0).abs() < 1e-3, "the rope pulls the hook with {at_hook} N against its {weight} N");
}

/// #64: a 50 kg hook hung 3 m under a fixed 0.5 m sheave, from a rope made fast 10 m to the sheave's left level with
/// its top, struck sideways at 11 m/s: it swings up past the sheave's tangent, where the rope runs straight from its
/// fast end and the sheave leaves its path, then falls back and the sheave takes the rope again. The rope between its
/// ends stays what it was to 1e-9 m at every step, and the hook gains no energy (its kinetic and potential, within
/// 0.5 % of its start's kinetic: the rope's stretch holds a little).
#[test]
fn a_hook_swung_over_its_sheave_leaves_it_and_takes_it_back() {
    let mut w = World::default();
    let g = w.settings().g().value();
    let anchor = fixed(&mut w, DVec3::new(-10.0, 0.5, 0.0));
    let wheel = fixed(&mut w, DVec3::ZERO);
    let kg = 50.0;
    let side = (kg / Material::STEEL.density.value()).cbrt();
    let mut desc =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(DVec3::new(0.5, -3.0, 0.0)));
    desc.velocity = DVec3::new(11.0, 0.0, 0.0);
    let hook = w.add_body(&desc).unwrap();
    let rim = crate::Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(0.5),
        sense: Sense::Negative,
        grip: crate::Grip::Turns,
        turns: 0,
    };
    let rope = RopeDesc {
        start: (anchor, Anchor::Point(DVec3::ZERO)),
        sheaves: vec![(wheel, rim)],
        end: (hook, DVec3::ZERO),
        diameter: Meters::new(D),
        mass: KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(EA),
        retardation: Seconds::new(0.002),
        tension: Newtons::new(kg * g),
    };
    let id = w.add_rope(&rope).unwrap();
    let length = w.rope_length(id).unwrap().value();
    let energy = |w: &World| {
        let (v, _) = w.velocity(hook).unwrap();
        0.5 * kg * v.length_squared() + kg * g * w.pose(hook).unwrap().position.y
    };
    let start = energy(&w);
    let (mut left, mut back, mut most) = (false, false, f64::MIN);
    for _ in 0..240 {
        sixtieth(&mut w);
        let on = w.rope_on_sheave(id, 1).unwrap();
        left |= !on;
        back |= left && on;
        let drift = w.rope_length(id).unwrap().value() - length;
        assert!(drift.abs() < 1e-9, "the rope's length changed by {drift} m");
        most = most.max(energy(&w) - start);
    }
    assert!(left && back, "the sheave left the path: {left}, and came back: {back}");
    assert!(most < 0.005 * 0.5 * kg * 121.0, "the hook gained {most} J");
    assert_eq!(w.faults(), 0);
}

/// The two-blocking rig: a drum at 10 m with its rope hanging from the drum's side to a 200 kg block 0.4 m under a
/// fixed head plate (its underside at 9 m; the rope passes through it, as through a boom head's sheave), the drum
/// turned by a motor of stall torque `stall` falling by its damping 1.5 kN·m a rad/s (a hydraulic motor at its relief
/// pressure), the rope's retardation `tau`, at 4 substeps. Returns the world, the drum's hinge, the block, the rope,
/// the head's underside, the drum's radius and the block's side.
pub(super) fn two_block_rig(stall: f64, tau: f64) -> (World, JointId, BodyId, crate::RopeId, f64, f64, f64) {
    let mut w = World::new(crate::Settings { substeps: 4, ..crate::Settings::default() });
    let g = w.settings().g().value();
    let (drum, hinge, r) = winch(&mut w, DVec3::new(0.0, 10.0, 0.0));
    let under = 9.0;
    let head = Shape::cuboid(DVec3::new(1.0, 0.2, 1.0));
    w.add_body(&BodyDesc::fixed(head, Material::STEEL, Pose::at(DVec3::new(r, under + 0.1, 0.0)))).unwrap();
    let kg = 200.0;
    let side = (kg / Material::STEEL.density.value()).cbrt();
    let block = block(&mut w, DVec3::new(r, under - 0.4 - side / 2.0, 0.0), kg);
    let rope = w.add_rope(&wound(drum, 30.0, block, 0.0, kg * g, tau)).unwrap();
    // Winding in turns the drum positively about z (the rope leaves clockwise).
    w.set_joint_drive(
        hinge,
        Drive::Torque { torque: NewtonMeters::new(stall), damping: NewtonMeterSecondsPerRadian::new(1500.0) },
    );
    (w, hinge, block, rope, under, r, side)
}

/// A hinge's rate, rad/s.
pub(super) fn rate(w: &World, hinge: JointId) -> f64 {
    match w.joint_motion(hinge) {
        Some(crate::JointMotion::Turning { rate, .. }) => rate.value(),
        Some(crate::JointMotion::Sliding { rate, .. }) => rate.value(),
        None => 0.0,
    }
}

/// What the two-blocking rig showed after the block reached the head: the rope's peak tension and its bound, the
/// drum's rate at contact and its most negative after, how far the block fell from the head and went into it, and
/// the rope's mean tension over the last second as a share of the motor's stall pull.
struct Blocked {
    peak: f64,
    bound: f64,
    came: f64,
    back: f64,
    fell: f64,
    into: f64,
    stalled: f64,
    faults: u64,
}

/// Runs the two-blocking rig with a stall torque of 1.5 kN·m for six seconds (the block meets the head at about 2.3).
/// The bound on the peak is the motor's stall pull plus all the kinetic energy at contact taken into the rope's
/// spring, `√(2 E k)` (`k = E A / L₀`).
fn two_block(tau: f64) -> Blocked {
    let stall = 1500.0;
    let (mut w, hinge, block, rope, under, r, side) = two_block_rig(stall, tau);
    let drum_inertia = 0.5 * Material::STEEL.density.value() * core::f64::consts::PI * 0.35_f64.powi(4) * 0.8;
    let mut out =
        Blocked { peak: 0.0, bound: 0.0, came: 0.0, back: 0.0, fell: 0.0, into: f64::MIN, stalled: 0.0, faults: 0 };
    let mut contact = false;
    for n in 0..360 {
        // Kept awake, so the stalled tension read is the solve's: stalled against the head, the rig would fall asleep
        // once within the sleep range, its tension as it stood then.
        w.wake(block);
        sixtieth(&mut w);
        let y = w.pose(block).unwrap().position.y + side / 2.0;
        let t = w.rope_tension(rope, 0).unwrap().value();
        if !contact && y > under - 2e-3 {
            contact = true;
            let v = w.velocity(block).unwrap().0.length();
            out.came = rate(&w, hinge);
            let energy = 0.5 * 200.0 * v * v + 0.5 * drum_inertia * out.came * out.came;
            out.bound = stall / r + (2.0 * energy * EA / w.rope_free_length(rope, 0).unwrap().value()).sqrt();
        }
        if contact {
            out.peak = out.peak.max(t);
            out.into = out.into.max(y - under);
            out.fell = out.fell.max(under - y);
            out.back = out.back.min(rate(&w, hinge));
        }
        if n >= 300 {
            out.stalled += t / 60.0 / (stall / r);
        }
    }
    assert!(contact, "the block never reached the head");
    out.faults = w.faults();
    out
}

/// #64: a winch hoisting its block into the head (two-blocking) stops at the block's contact. The contact carries the
/// rope's pull: the drum stalls and the rope's tension settles at the motor's stall torque over the drum's radius,
/// within 1 % (0.5 % low: the contact's soft push-out, read by the motor's damper); its peak as the drum is stopped
/// stays under the energy bound ([`two_block`]). The rope's spring gives the drum back no more than an underdamped
/// spring's restitution, `exp(−π ζ / √(1 − ζ²))` with `ζ = ω τ / 2` at the drum's frequency on the span,
/// `ω = √(k r² / I)` (0.46 here); the block bounces off the head by under 3 mm and goes into it by under 2 mm.
#[test]
fn a_winch_hoisting_into_two_block_stops_at_the_contact_with_its_tension_bounded() {
    let tau = 0.002;
    let b = two_block(tau);
    let inertia = 0.5 * Material::STEEL.density.value() * core::f64::consts::PI * 0.35_f64.powi(4) * 0.8;
    let r = 0.35 + D / 2.0;
    let zeta = 0.5 * tau * (EA / 1.14 * r * r / inertia).sqrt();
    let restitution = (-core::f64::consts::PI * zeta / (1.0 - zeta * zeta).sqrt()).exp();
    assert!(b.peak <= b.bound, "the rope's tension peaked at {} N, over the bound {} N", b.peak, b.bound);
    assert!(b.back > -restitution * b.came, "the drum came in at {} rad/s and was thrown back at {}", b.came, b.back);
    assert!(b.fell < 3e-3, "the block fell {} m from the head", b.fell);
    assert!(b.into < 2e-3, "the block went {} m into the head", b.into);
    assert!((b.stalled - 1.0).abs() < 0.01, "the stalled rope holds {} of the motor's stall pull", b.stalled);
    assert_eq!(b.faults, 0);
}

/// #104: a heavily damped rope (`τ` = 50 ms, its damper 3 MN·s/m on this span) hauled into two-block stops its drum
/// without throwing it back: overdamped (`ζ` = 6 at the drum's frequency on the span), the drum creeps to its stall and
/// never turns back, so it may leave the head at no more than a tenth of the rate it came in, and the block stays within
/// 3 mm of the head. It threw the drum back at −2.7 rad/s from 0.52 in (the block falling 6 cm and striking again) while
/// the damper read a turning drum's rate from its free motion's end (`kn-constraint`, `ropes.rs`), and at −0.15 rad/s
/// while the block's contact and its rope were solved in turn, the contact in the packed solver and the rope in the
/// general one; they are now solved in one block (`kn-constraint`, `block.rs`, a tied normal). Measured: the drum never
/// turns back, the block 1.0 mm from the head at most, the stalled rope at 0.995 of the motor's stall pull.
#[test]
fn a_heavily_damped_rope_into_two_block_does_not_throw_its_drum_back() {
    let b = two_block(0.05);
    assert!(b.back > -0.1 * b.came, "the drum came in at {} rad/s and was thrown back at {}", b.came, b.back);
    assert!(b.fell < 3e-3, "the block fell {} m from the head", b.fell);
}

/// #64: an anti-two-block switch (EN 13000) on the span from the head to the block, read each sixtieth after the
/// step, trips as the block comes within a quarter metre of the head, and the controls hold the drum there (its
/// motor at the load's torque, braked): the block stops short of the head and the rope holds its weight. The switch
/// is the controls' sensor; the rope's rows are the same with it or without.
#[test]
fn a_two_block_switch_stops_the_hoist_short_of_the_head() {
    let (mut w, hinge, block, rope, under, r, side) = two_block_rig(1500.0, 0.002);
    let g = w.settings().g().value();
    let at_contact = 10.0 - (under - side / 2.0);
    let mut switch = crate::TwoBlock::new(0, Meters::new(at_contact + 0.25), Meters::new(at_contact + 0.3));
    let (mut tripped, mut top, mut tension) = (None, f64::MIN, 0.0);
    for n in 0..240 {
        sixtieth(&mut w);
        top = top.max(w.pose(block).unwrap().position.y + side / 2.0);
        tension = w.rope_tension(rope, 0).unwrap().value();
        if switch.update(w.rope_span_length(rope, 0).unwrap()) && tripped.is_none() {
            tripped = Some(n);
            w.set_joint_drive(
                hinge,
                Drive::Torque {
                    torque: NewtonMeters::new(200.0 * g * r),
                    damping: NewtonMeterSecondsPerRadian::new(1e6),
                },
            );
        }
    }
    assert!(tripped.is_some(), "the switch never tripped");
    assert!(switch.tripped(), "the switch reset with the block held under it");
    assert!(under - top > 0.2, "the block came within {} m of the head", under - top);
    assert!((tension / (200.0 * g) - 1.0).abs() < 0.01, "the rope holds {tension} N of the block's {} N", 200.0 * g);
    assert_eq!(w.faults(), 0);
}
