//! A sleeping body's mass changing: slowly and a little, it sleeps on and its group is checked statically; fast or
//! by much, it wakes at once (`docs/decisions.md` §37, `world/reload.rs`).

use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters};

use super::{ground, sixtieth};
use crate::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Member, Pose, Section, Shape, World};

/// A solid cube of side `side` and mass `m`: `I = m s² / 6` about each axis (Meriam & Kraige, *Dynamics*, table D/4).
fn cube(m: f64, side: f64) -> MassProperties {
    let i = KilogramMetersSquared::new(m * side * side / 6.0);
    MassProperties { mass: Kilograms::new(m), inertia: [i; 3], volume: CubicMeters::new(side * side * side) }
}

/// A 0.4 m steel cube (502.4 kg) asleep on the ground after 2 s.
fn sleeping_box() -> (World, BodyId, f64) {
    let mut w = World::default();
    ground(&mut w);
    let shape = Shape::cuboid(DVec3::splat(0.4));
    let b = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 0.2, 0.0)))).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(b), "the box did not fall asleep");
    (w, b, 0.064 * 7850.0)
}

/// Filled at `rate` of its mass a second (compounding, a step at a time) for `seconds`; returns whether it was asleep
/// after every step.
fn pour(w: &mut World, b: BodyId, m0: f64, rate: f64, seconds: f64) -> (bool, f64) {
    let step = w.settings().step.value();
    let (mut m, mut asleep) = (m0, true);
    let mut t = 0.0;
    while t < seconds {
        m *= 1.0 + rate * step;
        assert!(w.set_mass(b, cube(m, 0.4)));
        w.step();
        asleep &= w.is_asleep(b);
        t += step;
    }
    (asleep, m)
}

/// Filled at 0.9 % of its mass a second for 4 s (3.6 % in all), the box sleeps on: a box's contact forces on flat
/// ground scale with its weight, and nothing in it nears a limit. Woken afterwards, it stands where it lay, its new
/// mass carried: within 0.1 mm and 1 mm/s over a second.
#[test]
fn a_slow_pour_leaves_a_sleeping_box_asleep() {
    let (mut w, b, m0) = sleeping_box();
    let (asleep, m) = pour(&mut w, b, m0, 0.009, 4.0);
    assert!(asleep, "a 0.9 %/s pour woke the box");
    assert!(m > 1.03 * m0, "{m} kg");
    let at = w.pose(b).unwrap().position;
    w.apply_force(b, DVec3::ZERO, at);
    for _ in 0..60 {
        sixtieth(&mut w);
        let (p, (v, _)) = (w.pose(b).unwrap().position, w.velocity(b).unwrap());
        assert!(
            (p - at).length() < 1e-4 && v.length() < 1e-3,
            "woken, it moved {} m at {} m/s",
            (p - at).length(),
            v.length()
        );
    }
}

/// Filled at 5 % of its mass a second, the box wakes at the first change; so does a single change of 2 % after 3 s
/// asleep, slower on average than 1 % a second but larger than 1 % in one go.
#[test]
fn a_fast_or_large_change_wakes_at_once() {
    let (mut w, b, m0) = sleeping_box();
    assert!(w.set_mass(b, cube(m0 * (1.0 + 0.05 / 240.0), 0.4)));
    assert!(!w.is_asleep(b), "a 5 %/s pour left the box asleep");
    let (mut w, b, m0) = sleeping_box();
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(b));
    assert!(w.set_mass(b, cube(m0 * 1.02, 0.4)));
    assert!(!w.is_asleep(b), "a 2 % change in one go left the box asleep");
}

/// A 1 m steel beam (100 mm square, 78.5 kg) welded to a wall by a 25 mm square weld, a 0.2 m steel cube (62.8 kg)
/// resting at its tip, centred 0.85 m out. The weld's bending stress is `σ = 6 M / b³` (Gere & Goodno, eq. 5-13)
/// with `M = m_beam g · 0.5 + m_cube g · 0.85` (909 N·m), 0.74 of steel's 470 MPa at the start. The cube is filled at
/// 0.99 % of its mass a second. Asleep, the static check bounds the weld's moment by the extra weight times the beam's
/// reach (1 m): it must sleep on while the cube has gained under 25 % (a true utilisation of 0.83), wake before the
/// true utilisation reaches 1 (a gain of 47 %), and the weld must hold, unbroken, when woken.
#[test]
fn a_slow_pour_wakes_a_group_whose_weld_nears_its_strength() {
    let mut w = World::default();
    let wall = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::splat(0.6)),
            Material::CONCRETE,
            Pose::at(DVec3::new(-0.3, 1.0, 0.0)),
        ))
        .unwrap();
    let beam = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::new(1.0, 0.1, 0.1)),
            Material::STEEL,
            Pose::at(DVec3::new(0.5, 1.0, 0.0)),
        ))
        .unwrap();
    let member = Member {
        section: Section::Rectangle { y: Meters::new(0.025), z: Meters::new(0.025) },
        material: Material::STEEL,
    };
    let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.3, 0.0, 0.0), DVec3::new(-0.5, 0.0, 0.0), DVec3::X)
        .with_member(member);
    let weld = w.add_joint(wall, beam, &weld).unwrap();
    let m0 = 0.008 * 7850.0;
    let load = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::splat(0.2)),
            Material::STEEL,
            Pose::at(DVec3::new(0.85, 1.15, 0.0)),
        ))
        .unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(beam) && w.is_asleep(load), "the beam and its load did not fall asleep");
    let u0 = w.joint_stress(weld).unwrap().utilisation;
    assert!((u0 - 0.74).abs() < 0.03, "utilisation {u0} at rest, 0.74 by hand");
    let step = w.settings().step.value();
    let mut m = m0;
    let mut woke_at = None;
    for _ in 0..(240 * 60) {
        m *= 1.0 + 0.0099 * step;
        assert!(w.set_mass(load, cube(m, 0.2)));
        w.step();
        assert!(!w.is_broken(weld), "the weld broke at {} kg", m);
        if !w.is_asleep(beam) {
            woke_at = Some(m);
            break;
        }
    }
    let woke_at = woke_at.expect("the pour never woke the beam");
    assert!(woke_at > 1.25 * m0 && woke_at < 1.47 * m0, "woke at {woke_at} kg of {m0}");
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let u = w.joint_stress(weld).unwrap().utilisation;
    let by_hand = 6.0 * (78.5 * 0.5 + woke_at * 0.85) * w.settings().g().value() / (0.025_f64.powi(3) * 470e6);
    assert!(!w.is_broken(weld) && (u - by_hand).abs() < 0.05 && u < 1.0, "utilisation {u} woken, {by_hand} by hand");
}

/// A steel box on a concrete slope, asleep after 3 s, then filled at 0.9 % a second for 2 s: on 20° its friction is
/// 0.61 of its cone (`tan θ / μ`, μ = 0.6) and it sleeps on; on 30° it is 0.96, past the check's 0.9 of the cone,
/// and it wakes. The check reads the solver's impulses as the box fell asleep, which carry a little of the biased
/// pass's push in the normal: on 28.6° (0.91 by the statics) they read 0.86, and the box slept on (§37).
#[test]
fn a_slow_pour_wakes_a_box_near_its_friction_cone() {
    for (degrees, wakes) in [(20.0_f64, false), (30.0, true)] {
        let theta = degrees.to_radians();
        let mut w = World::default();
        let tilt = DQuat::from_rotation_z(theta);
        w.add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)),
            Material::CONCRETE,
            Pose::new(DVec3::ZERO, tilt),
        ))
        .unwrap();
        let b = w
            .add_body(&BodyDesc::dynamic(
                Shape::cuboid(DVec3::splat(0.4)),
                Material::STEEL,
                Pose::new(tilt * DVec3::Y * 0.7, tilt),
            ))
            .unwrap();
        for _ in 0..180 {
            sixtieth(&mut w);
        }
        assert!(w.is_asleep(b), "the box on {degrees}° did not fall asleep");
        let (asleep, _) = pour(&mut w, b, 0.064 * 7850.0, 0.009, 2.0);
        assert_eq!(asleep, !wakes, "on {degrees}°: asleep through the pour {asleep}");
    }
}
