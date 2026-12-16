//! A rope's known limits closed (#64, decisions §22): its own weight, a rim it no longer wraps leaving its path, and a
//! hook block hoisted into its boom head (two-blocking).

use super::sixtieth;
use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use crate::{Anchor, BodyDesc, BodyId, Drive, Drum, JointId, JointKind, Material, Pose, RopeDesc, Sense, Shape, World};

/// A 40 mm wire rope's `E A` (as `ropes.rs`) and diameter.
const EA: f64 = 7.3e7;
const D: f64 = 0.04;

fn fixed(w: &mut World, at: DVec3) -> BodyId {
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A steel block of `kg`.
fn block(w: &mut World, at: DVec3, kg: f64) -> BodyId {
    let side = (kg / Material::STEEL.density.value()).cbrt();
    w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A winch drum, a 0.8 m steel cylinder of 0.35 m about z at `at` on a hinge to a fixed base: the drum, its hinge and
/// its rope's centreline radius.
fn winch(w: &mut World, at: DVec3) -> (BodyId, JointId, f64) {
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
fn wound(drum: BodyId, spooled: f64, end: BodyId, kg_m: f64, tension: f64, tau: f64) -> RopeDesc {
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
