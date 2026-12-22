//! Ropes over sheaves and drums against hand calculations: a load held over a sheave (issue #48), its rope's
//! stretch, an Atwood machine over a sheave with inertia, a winch hoisting, and a rope slipping over a bar at its
//! capstan ratio.

use super::sixtieth;
use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use crate::{
    Anchor, BodyDesc, BodyId, Drive, Drum, Grip, JointKind, Material, Pose, RopeDesc, RopeId, Sense, Settings, Shape,
    Sheave, World,
};

/// A 40 mm wire rope: about 58 % of its circle is steel, at a rope modulus of about 100 GPa, so `E A` ≈ 73 MN
/// (Feyrer, *Wire Ropes*, 2nd ed., 2015: fill factors of 0.5 to 0.6, rope moduli of 80 to 120 GPa).
const EA: f64 = 7.3e7;
const D: f64 = 0.04;

fn fixed(w: &mut World, at: DVec3) -> BodyId {
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A sheave of `radius` (its rope's centreline `radius + D/2`), a 0.1 m wide steel disc on a hinge about z at `at`
/// (a cylinder's axis is its local x).
fn sheave(w: &mut World, at: DVec3, radius: f64) -> BodyId {
    let frame = fixed(w, at + DVec3::new(0.0, 0.0, 0.3));
    let shape = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(radius) };
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let disc = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, turn))).unwrap();
    let pose = w.pose(frame).unwrap();
    let mut desc = crate::JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    let frame_rot = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    desc.anchor_parent = pose.inverse().transform_point(at);
    desc.frame_parent = pose.rotation.inverse() * frame_rot;
    desc.anchor_child = DVec3::ZERO;
    desc.frame_child = turn.inverse() * frame_rot;
    w.add_joint(frame, disc, &desc).unwrap();
    disc
}

fn block(w: &mut World, at: DVec3, kg: f64) -> BodyId {
    let side = (kg / Material::STEEL.density.value()).cbrt();
    w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A rim on a sheave disc: its axis is the cylinder's own, local x (world z, as `sheave` turns it). On the fixed bar
/// (unturned) the axis is z.
fn rim(radius: f64, sense: Sense, grip: Grip) -> Sheave {
    Sheave { centre: DVec3::ZERO, axis: DVec3::X, radius: Meters::new(radius + D / 2.0), sense, grip, turns: 0 }
}

fn rope(start: (BodyId, Anchor), sheaves: Vec<(BodyId, Sheave)>, end: BodyId, tension: f64, tau: f64) -> RopeDesc {
    RopeDesc {
        start,
        sheaves,
        end: (end, DVec3::ZERO),
        diameter: Meters::new(D),
        mass: kn_units::KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(EA),
        retardation: Seconds::new(tau),
        tension: Newtons::new(tension),
    }
}

/// A block of `kg` hung over a 0.45 m sheave from a rope made fast 2 m to the sheave's left, laid at `kg g`, stepped
/// at 240 Hz in `substeps`; how far it sinks in 2 s, and the share of its weight its rope carries on average over the
/// first second. (A loose body hung from rest rings once about its rope's stretch, `kn-constraint`'s `ropes.rs`,
/// until it settles and sleeps.)
fn hold(kg: f64, substeps: usize) -> (f64, f64) {
    let step = kn_units::Seconds::new(1.0 / 240.0);
    let mut w = World::new(Settings { substeps, step, ..Settings::default() });
    let centre = DVec3::new(0.0, 6.0, 0.0);
    let r = 0.45 + D / 2.0;
    let anchor = fixed(&mut w, centre + DVec3::new(-2.0, r, 0.0));
    let disc = sheave(&mut w, centre, 0.45);
    let load = block(&mut w, centre + DVec3::new(r, -2.0, 0.0), kg);
    let g = w.settings().g().value();
    let desc = rope(
        (anchor, Anchor::Point(DVec3::ZERO)),
        vec![(disc, rim(0.45, Sense::Negative, Grip::Turns))],
        load,
        kg * g,
        0.0,
    );
    let id = w.add_rope(&desc).unwrap();
    let start = w.pose(load).unwrap().position.y;
    let mut mean = 0.0;
    for n in 0..480 {
        w.step();
        let carried = w.rope_tension(id, 1).unwrap().value() / (kg * g);
        if n < 240 {
            mean += carried / 240.0;
        }
    }
    (start - w.pose(load).unwrap().position.y, mean)
}

/// Issue #48: a load hung over a sheave holds where it hangs, laid at its weight, for 50 kg, 500 kg and 5 t at 1, 4
/// and 16 substeps: it sinks under 2 mm in 2 s, and its rope carries its weight within 1 % on average. (A rope of capsule
/// links lying in contact on the sheave sank 0.1 to 0.5 m.)
#[test]
fn a_load_hung_over_a_sheave_holds_where_it_hangs() {
    for substeps in [1, 4, 16] {
        for kg in [50.0, 500.0, 5000.0] {
            let (sank, carried) = hold(kg, substeps);
            assert!(sank.abs() < 2e-3, "{kg} kg at {substeps} substeps: sank {sank} m");
            assert!((carried - 1.0).abs() < 1e-2, "{kg} kg at {substeps} substeps: carries {carried} of its weight");
        }
    }
}

/// Laid slack and let go, a 5 t load settles with its rope stretched by `m g L / (E A)`: its two spans, 2 m and
/// 2 m, stretch 2.69 mm under 49 kN (the arc on the sheave turns with it and does not stretch). Damped hard
/// (`τ` = 0.05 s) so it settles within the second. Tolerance 1 %.
#[test]
fn a_rope_stretches_by_its_load_over_its_stiffness() {
    let mut w = World::default();
    let centre = DVec3::new(0.0, 6.0, 0.0);
    let r = 0.45 + D / 2.0;
    let anchor = fixed(&mut w, centre + DVec3::new(-2.0, r, 0.0));
    let disc = sheave(&mut w, centre, 0.45);
    let kg = 5000.0;
    let load = block(&mut w, centre + DVec3::new(r, -2.0, 0.0), kg);
    let desc = rope(
        (anchor, Anchor::Point(DVec3::ZERO)),
        vec![(disc, rim(0.45, Sense::Negative, Grip::Turns))],
        load,
        0.0,
        0.05,
    );
    w.add_rope(&desc).unwrap();
    let start = w.pose(load).unwrap().position.y;
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    let g = w.settings().g().value();
    let expected = kg * g * 4.0 / EA;
    let sank = start - w.pose(load).unwrap().position.y;
    assert!((sank / expected - 1.0).abs() < 0.01, "sank {sank} m, expected {expected} m");
}

/// An Atwood machine over a sheave with inertia: 10 kg and 15 kg over a 0.3 m steel sheave of moment `I` accelerate
/// at `g (m₂ − m₁) / (m₁ + m₂ + I / r²)`, `r` the rope's centreline radius. Measured by the distance the heavier
/// falls in 0.5 s from rest (`a t² / 2`). Tolerance 1 %.
#[test]
fn an_atwood_machine_over_a_heavy_sheave_accelerates_as_its_inertia_says() {
    let mut w = World::default();
    let centre = DVec3::new(0.0, 6.0, 0.0);
    let r = 0.3 + D / 2.0;
    let disc = sheave(&mut w, centre, 0.3);
    let light = block(&mut w, centre + DVec3::new(-r, -2.0, 0.0), 10.0);
    let heavy = block(&mut w, centre + DVec3::new(r, -2.0, 0.0), 15.0);
    let desc = rope(
        (light, Anchor::Point(DVec3::ZERO)),
        vec![(disc, rim(0.3, Sense::Negative, Grip::Turns))],
        heavy,
        0.0,
        0.0,
    );
    w.add_rope(&desc).unwrap();
    let start = w.pose(heavy).unwrap().position.y;
    let steps = 30;
    for _ in 0..steps {
        sixtieth(&mut w);
    }
    let t = f64::from(steps) / 60.0;
    let g = w.settings().g().value();
    let mass = Material::STEEL.density.value() * core::f64::consts::PI * 0.3 * 0.3 * 0.1;
    let inertia = 0.5 * mass * 0.3 * 0.3;
    let a = g * 5.0 / (25.0 + inertia / (r * r));
    let fell = start - w.pose(heavy).unwrap().position.y;
    assert!((fell / (0.5 * a * t * t) - 1.0).abs() < 0.01, "fell {fell} m, expected {} m", 0.5 * a * t * t);
}

/// A winch's drum turned at 1 rad/s winds its rope in at its layer's radius: a 500 kg hook rises at `r ω`,
/// 0.37 m/s on a 0.35 m drum with 40 mm rope, while the drum's first layer holds the rope wound on (20 m, under the
/// 46.5 m it holds). Measured over the second half of 2 s, after the drive has taken up the load. Tolerance 0.5 %.
#[test]
fn a_winch_hoists_at_its_drums_radius_times_its_speed() {
    let mut w = World::default();
    let drum_at = DVec3::new(0.0, 3.0, 0.0);
    let base = fixed(&mut w, drum_at + DVec3::new(0.0, 0.0, 0.6));
    let shape = Shape::Cylinder { half_length: Meters::new(0.4), radius: Meters::new(0.35) };
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let drum = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(drum_at, turn))).unwrap();
    let pose = w.pose(base).unwrap();
    let frame_rot = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut desc = crate::JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pose.inverse().transform_point(drum_at);
    desc.frame_parent = pose.rotation.inverse() * frame_rot;
    desc.frame_child = turn.inverse() * frame_rot;
    let hinge = w.add_joint(base, drum, &desc).unwrap();
    let r = 0.35 + D / 2.0;
    let hook = block(&mut w, drum_at + DVec3::new(r, -2.5, 0.0), 500.0);
    let drum_rim = Drum {
        centre: DVec3::ZERO,
        axis: turn.inverse() * DVec3::Z,
        radius: Meters::new(r),
        width: Meters::new(0.8),
        spooled: Meters::new(20.0),
        sense: Sense::Negative,
    };
    let g = w.settings().g().value();
    let rope_id: RopeId = w.add_rope(&rope((drum, Anchor::Drum(drum_rim)), Vec::new(), hook, 500.0 * g, 0.0)).unwrap();
    // Winding in is turning positively about z (the rope leaves clockwise): a stiff drive at +1 rad/s.
    let damping = 1e7;
    w.set_joint_drive(
        hinge,
        Drive::Torque { torque: NewtonMeters::new(damping), damping: NewtonMeterSecondsPerRadian::new(damping) },
    );
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let (y0, spool0) = (w.pose(hook).unwrap().position.y, w.rope_spooled(rope_id).unwrap().value());
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let rose = w.pose(hook).unwrap().position.y - y0;
    assert!((rose / r - 1.0).abs() < 5e-3, "rose {rose} m in 1 s, expected {r} m");
    let wound = w.rope_spooled(rope_id).unwrap().value() - spool0;
    assert!((wound / rose - 1.0).abs() < 5e-3, "wound {wound} m for {rose} m risen");
}

/// A rope over a fixed bar of friction `μ` wrapped half a turn: 10 kg against 15 kg holds (`15 / 10 < e^{0.3 π}`),
/// and with `μ` = 0.1 (`κ = e^{0.1 π}`), 30 kg against 10 kg slips at `g (m₂ − κ m₁) / (m₂ + κ m₁)`. Measured by
/// the fall in 0.5 s from rest. Tolerances: 1 mm held; 3 % slipping (the slip follows the tensions a substep late).
#[test]
fn a_rope_over_a_bar_holds_and_slips_at_its_capstan_ratio() {
    let run = |mu: f64, (m1, m2): (f64, f64)| {
        let mut w = World::default();
        let centre = DVec3::new(0.0, 6.0, 0.0);
        let r = 0.1 + D / 2.0;
        let bar = fixed(&mut w, centre);
        let light = block(&mut w, centre + DVec3::new(-r, -2.0, 0.0), m1);
        let heavy = block(&mut w, centre + DVec3::new(r, -2.0, 0.0), m2);
        let grip = Grip::Slides { friction: mu };
        let on_bar = Sheave { axis: DVec3::Z, ..rim(0.1, Sense::Negative, grip) };
        let desc = rope((light, Anchor::Point(DVec3::ZERO)), vec![(bar, on_bar)], heavy, 0.0, 0.0);
        w.add_rope(&desc).unwrap();
        let start = w.pose(heavy).unwrap().position.y;
        for _ in 0..30 {
            sixtieth(&mut w);
        }
        (start - w.pose(heavy).unwrap().position.y, w.settings().g().value())
    };
    let (held, _) = run(0.3, (10.0, 15.0));
    assert!(held.abs() < 1e-3, "held: fell {held} m");
    // At `μ` = 0.4 the ratio is 3.5: past 2, friction taken from the tension a solve before grew without end (decisions §862).
    for (mu, heavy) in [(0.1, 30.0), (0.4, 60.0)] {
        let (fell, g) = run(mu, (10.0, heavy));
        let kappa = (mu * core::f64::consts::PI).exp();
        let expected = 0.125 * g * (heavy - kappa * 10.0) / (heavy + kappa * 10.0);
        assert!((fell / expected - 1.0).abs() < 0.03, "slipped at {mu}: fell {fell} m, expected {expected} m");
    }
}

/// Review of round 7, finding 1: a rope over two fixed bars side by side, a quarter turn on each, both slipping the
/// same way. Each bar multiplies the tension by `e^{μ π / 2}`, so together they hold as one half-turn bar, `κ =
/// e^{μ π}`: 30 kg against 10 kg at `μ` = 0.1 slips at `g (m₂ − κ m₁) / (m₂ + κ m₁)`, as over one bar. The rope is
/// laid slack between the bars, so the first bar slips the wrong way until that span takes up; the acceleration is
/// measured once it has, from the heavy block's heights at 0.2, 0.35 and 0.5 s. Tolerance 3 %. Before the fix the
/// third span followed the first by the second bar's friction alone.
#[test]
fn a_rope_slipping_over_two_bars_holds_by_both_their_frictions() {
    let mut w = World::default();
    let (left, right) = (DVec3::new(0.0, 6.0, 0.0), DVec3::new(1.5, 6.0, 0.0));
    let r = 0.1 + D / 2.0;
    let bar_a = fixed(&mut w, left);
    let bar_b = fixed(&mut w, right);
    let light = block(&mut w, left + DVec3::new(-r, -2.0, 0.0), 10.0);
    let heavy = block(&mut w, right + DVec3::new(r, -2.0, 0.0), 30.0);
    let on_bar = Sheave { axis: DVec3::Z, ..rim(0.1, Sense::Negative, Grip::Slides { friction: 0.1 }) };
    let desc = rope((light, Anchor::Point(DVec3::ZERO)), vec![(bar_a, on_bar), (bar_b, on_bar)], heavy, 0.0, 0.0);
    w.add_rope(&desc).unwrap();
    let mut heights = Vec::new();
    for k in 1..=30 {
        sixtieth(&mut w);
        if k == 12 || k == 21 || k == 30 {
            heights.push(w.pose(heavy).unwrap().position.y);
        }
    }
    let dt = 9.0 / 60.0;
    let a = -(heights[2] - 2.0 * heights[1] + heights[0]) / (dt * dt);
    let g = w.settings().g().value();
    let kappa = (0.1 * core::f64::consts::PI).exp();
    let expected = g * (30.0 - kappa * 10.0) / (30.0 + kappa * 10.0);
    assert!((a / expected - 1.0).abs() < 0.03, "slips at {a} m/s², expected {expected} m/s²");
}

/// A drum with 0.2 m of rope left, free on its hinge, lets its 500 kg hook fall: once the rope runs out, its end,
/// made fast to the drum, holds the hook, and the drum and hook together never gain energy (kinetic and the hook's
/// potential; the rope's stretch holds under 1 J of the 1 J allowed). The rope's end was not modelled: the span's
/// row read the drum's surface turning as rope paid out when none was left, the drum spun on under the rope's whole
/// tension, and the hook hung where it was (the round 9 review, finding 1).
#[test]
fn a_drum_run_out_of_rope_holds_its_hook_by_the_ropes_end() {
    let mut w = World::default();
    let drum_at = DVec3::new(0.0, 3.0, 0.0);
    let base = fixed(&mut w, drum_at + DVec3::new(0.0, 0.0, 0.6));
    let shape = Shape::Cylinder { half_length: Meters::new(0.4), radius: Meters::new(0.35) };
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let drum = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(drum_at, turn))).unwrap();
    let pose = w.pose(base).unwrap();
    let frame_rot = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut desc = crate::JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pose.inverse().transform_point(drum_at);
    desc.frame_parent = pose.rotation.inverse() * frame_rot;
    desc.frame_child = turn.inverse() * frame_rot;
    w.add_joint(base, drum, &desc).unwrap();
    let r = 0.35 + D / 2.0;
    let hook = block(&mut w, drum_at + DVec3::new(r, -2.5, 0.0), 500.0);
    let drum_rim = Drum {
        centre: DVec3::ZERO,
        axis: turn.inverse() * DVec3::Z,
        radius: Meters::new(r),
        width: Meters::new(0.8),
        spooled: Meters::new(0.2),
        sense: Sense::Negative,
    };
    let g = w.settings().g().value();
    let rope_id = w.add_rope(&rope((drum, Anchor::Drum(drum_rim)), Vec::new(), hook, 500.0 * g, 0.0)).unwrap();
    let energy = |w: &World| w.kinetic_energy().value() + 500.0 * g * w.pose(hook).unwrap().position.y;
    let start = energy(&w);
    let y0 = w.pose(hook).unwrap().position.y;
    for step in 0..240 {
        sixtieth(&mut w);
        let e = energy(&w);
        assert!(e <= start + 1.0, "step {step}: gained {} J", e - start);
    }
    assert!(w.rope_spooled(rope_id).unwrap().value() <= 1e-9, "the drum kept rope");
    let fell = y0 - w.pose(hook).unwrap().position.y;
    assert!(fell > 0.15 && fell < 0.2 + 2.0 * r, "the hook fell {fell} m on 0.2 m of rope");
}
