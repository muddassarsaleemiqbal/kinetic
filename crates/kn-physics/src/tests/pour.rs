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

/// A 1 m steel beam (100 mm square, 78.5 kg) welded to a wall by a `side` square weld, a cube of `size` and mass `m0`
/// resting on it, centred `x` out (set down at a quarter of it and loaded over 2 s), asleep; then the cube filled at 0.99 % of its mass a second until the beam wakes.
/// The weld's bending stress is `σ = 6 M / b³` (Gere & Goodno, eq. 5-13) with `M = m_beam g · 0.5 + m g x`.
/// Returns the utilisation at rest by the solver and by hand, the cube's mass when the beam woke, and the weld's
/// utilisation a second after, by the solver and by hand; the weld must not break.
fn cantilever_pour(m0: f64, side: f64, (size, x): (f64, f64)) -> ((f64, f64), f64, (f64, f64)) {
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
        section: Section::Rectangle { y: Meters::new(side), z: Meters::new(side) },
        material: Material::STEEL,
    };
    let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.3, 0.0, 0.0), DVec3::new(-0.5, 0.0, 0.0), DVec3::X)
        .with_member(member);
    let weld = w.add_joint(wall, beam, &weld).unwrap();
    let load = w
        .add_body(
            &BodyDesc::dynamic(
                Shape::cuboid(DVec3::splat(size)),
                Material::STEEL,
                Pose::at(DVec3::new(x, 1.05 + size / 2.0, 0.0)),
            )
            .with_mass(cube(m0 / 4.0, size)),
        )
        .unwrap();
    // Loaded gradually, awake: set down at its full mass, its landing's impulse would read past the weld's strength.
    for k in 1..=480 {
        assert!(w.set_mass(load, cube(m0 / 4.0 + 0.75 * m0 * f64::from(k) / 480.0, size)));
        w.step();
    }
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(beam) && w.is_asleep(load), "the beam and its load did not fall asleep");
    let g = w.settings().g().value();
    let by_hand = |m: f64| 6.0 * (78.5 * 0.5 + m * x) * g / (side.powi(3) * 470e6);
    let rest = (w.joint_stress(weld).unwrap().utilisation, by_hand(m0));
    let step = w.settings().step.value();
    let mut m = m0;
    let mut woke_at = None;
    for _ in 0..(240 * 60) {
        m *= 1.0 + 0.0099 * step;
        assert!(w.set_mass(load, cube(m, size)));
        w.step();
        assert!(!w.is_broken(weld), "the weld broke at {} kg", m);
        if !w.is_asleep(beam) {
            woke_at = Some(m);
            break;
        }
    }
    let woke_at = woke_at.expect("the pour never woke the beam");
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    assert!(!w.is_broken(weld), "the weld broke once woken");
    (rest, woke_at, (w.joint_stress(weld).unwrap().utilisation, by_hand(woke_at)))
}

/// A 62.8 kg cube on the beam, its weld 25 mm square: 0.74 of steel's 470 MPa at rest. The pour wakes the group
/// at the cap, the cube's load 5 % from where it slept (a true utilisation of 0.77), and the weld holds. (The check
/// once bounded the weld's moment by the extra weight times the beam's whole reach and slept on to a gain of 25 % to
/// 47 %; the cap now bounds every tree's change, `reload.rs`. A weld set near its strength at rest, to be crossed
/// within the cap, cannot be built reliably: loaded gradually, the solver's reading of a weld at 0.875 by hand swung
/// to 0.96 and broke it. The weld's change itself is checked exactly, `world/reload/tests.rs`.)
#[test]
fn a_slow_pour_wakes_a_group_at_the_cap() {
    let m0 = 0.008 * 7850.0;
    let ((u0, hand0), woke_at, (u, hand)) = cantilever_pour(m0, 0.025, (0.2, 0.85));
    assert!((u0 - hand0).abs() < 0.03 && (hand0 - 0.74).abs() < 0.005, "utilisation {u0} at rest, {hand0} by hand");
    assert!(woke_at > 1.045 * m0 && woke_at < 1.055 * m0, "woke at {woke_at} kg of {m0}");
    assert!((u - hand).abs() < 0.05 && u < 1.0, "utilisation {u} woken, {hand} by hand");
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

/// A solid box's mass properties: `I = m (b² + c²) / 12` about each axis (Meriam & Kraige, *Dynamics*, table D/4).
fn boxed(m: f64, size: DVec3) -> MassProperties {
    let s = size * size;
    let i = [s.y + s.z, s.x + s.z, s.x + s.y].map(|x| KilogramMetersSquared::new(m * x / 12.0));
    MassProperties { mass: Kilograms::new(m), inertia: i, volume: CubicMeters::new(size.x * size.y * size.z) }
}

/// A body of `size` and mass `m` at `pose`.
fn body(w: &mut World, size: DVec3, m: f64, pose: Pose) -> BodyId {
    w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, pose).with_mass(boxed(m, size))).unwrap()
}

/// Steps `w` once with `b`'s mass multiplied by `1 + rate h` (a pour, or a drain for a negative rate); its new mass.
fn pour_step(w: &mut World, b: BodyId, m: f64, size: DVec3, rate: f64) -> f64 {
    let m = m * (1.0 + rate * w.settings().step.value());
    assert!(w.set_mass(b, boxed(m, size)));
    w.step();
    m
}

/// The round 21 review, finding 1. A 20 kg, 1 m plank lies on a fixed block with 0.6 m on it, its centre 0.1 m inside
/// the edge; a 0.1 m bucket sits at its overhanging end, centred 0.35 m past the edge, everything asleep. Filled at
/// 0.9 % a second, the plank tips about the edge once `m_b · 0.35 > 20 · 0.1` (5.71 kg, at 77 s from 2.86 kg). The
/// static check read the plank's friction alone, never its moments: it slept on, level, under any load. It must stay
/// level (under 1°) while the bucket is under 0.95 of the tipping mass, never sleep past it, and have tipped (5°)
/// once the bucket has 1.1 of it.
#[test]
fn a_slow_pour_tips_a_plank_over_its_edge() {
    let mut w = World::default();
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(0.6, 1.0, 0.6)),
        Material::CONCRETE,
        Pose::at(DVec3::new(-0.3, 0.5, 0.0)),
    ))
    .unwrap();
    let plank = body(&mut w, DVec3::new(1.0, 0.05, 0.3), 20.0, Pose::at(DVec3::new(-0.1, 1.025, 0.0)));
    let size = DVec3::splat(0.1);
    let tip = 20.0 * 0.1 / 0.35;
    let mut m = tip / 2.0;
    let bucket = body(&mut w, size, m, Pose::at(DVec3::new(0.35, 1.1, 0.0)));
    for _ in 0..240 * 2 {
        w.step();
    }
    assert!(w.is_asleep(plank) && w.is_asleep(bucket), "the plank and its bucket did not fall asleep");
    let tilt = |w: &World| (w.pose(plank).unwrap().rotation * DVec3::X).y.asin().to_degrees().abs();
    while m < 1.1 * tip {
        m = pour_step(&mut w, bucket, m, size, 0.009);
        if m < 0.95 * tip {
            assert!(tilt(&w) < 1.0, "tilted {}° with the bucket at {m} kg, tipping at {tip}", tilt(&w));
        } else {
            assert!(!w.is_asleep(plank) || m < tip, "asleep, level, with the bucket at {m} kg past {tip}");
        }
    }
    assert!(tilt(&w) > 5.0, "level ({}°) with the bucket at {m} kg, 1.1 of the tipping {tip}", tilt(&w));
}

/// A plank of `plank` kg, 2.2 m, balanced on a fixed 0.1 m block, a box of `load` kg on one end and a bucket of
/// `load` kg on the other (1 m out each side), asleep. The bucket is drained at 0.9 % a second. The plank tips towards
/// the box once the load's resultant passes the block's edge, 0.05 m: `(load − m_b) · 1 > 0.05 (plank + load + m_b)`.
/// It must stay level (under 2°: the plank rocks about a degree on its contacts' compliance before it tips) while the
/// bucket keeps over `level`, never sleep past the tipping mass, and have tipped (20°) by `tipped` kg.
fn drain_tips(plank: f64, load: f64, level: f64, tipped: f64) {
    let mut w = World::default();
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(0.1, 1.0, 0.6)),
        Material::CONCRETE,
        Pose::at(DVec3::Y * 0.5),
    ))
    .unwrap();
    let plank_id = body(&mut w, DVec3::new(2.2, 0.05, 0.3), plank, Pose::at(DVec3::Y * 1.025));
    let size = DVec3::splat(0.2);
    body(&mut w, size, load, Pose::at(DVec3::new(-1.0, 1.15, 0.0)));
    let mut m = load;
    let bucket = body(&mut w, size, m, Pose::at(DVec3::new(1.0, 1.15, 0.0)));
    for _ in 0..240 * 2 {
        w.step();
    }
    assert!(w.is_asleep(plank_id) && w.is_asleep(bucket), "the see-saw did not fall asleep");
    let tip = (load - 0.05 * (plank + load)) / 1.05;
    let tilt = |w: &World| (w.pose(plank_id).unwrap().rotation * DVec3::X).y.asin().to_degrees().abs();
    while m > tipped {
        m = pour_step(&mut w, bucket, m, size, -0.009);
        if m > level {
            assert!(tilt(&w) < 2.0, "tilted {}° with the bucket at {m} kg, tipping at {tip}", tilt(&w));
        }
        assert!(!w.is_asleep(plank_id) || m > tip, "asleep, level, with the bucket at {m} kg, past {tip}");
    }
    assert!(tilt(&w) > 20.0, "level ({}°) with the bucket drained to {m} kg, tipping at {tip}", tilt(&w));
}

/// The round 21 review, finding 2: a 40 kg plank, 30 kg loads, tipping at 25.24 kg (19.3 s). A mass that fell was
/// never checked: the plank slept on, level, the box held up by nothing.
#[test]
fn a_slow_drain_tips_a_balanced_plank() {
    drain_tips(40.0, 30.0, 26.5, 23.0);
}

/// The same with loads heavier than the plank: a 20 kg plank, 50 kg loads, tipping at 44.29 kg (11.6 s). Once the
/// bucket drained and the plank woke, the box slept on its end, heavier than the plank: asleep, it no longer loaded
/// it, and the plank's end rose into it as into a wall; it never tipped (0.1° at 42 kg; #95).
#[test]
fn a_slow_drain_tips_a_plank_lighter_than_its_loads() {
    drain_tips(20.0, 50.0, 46.0, 42.0);
}

/// A 20 kg, 3 m plank leaning as a ladder at `cot θ = 0.9` against a frictionless wall, its foot on concrete
/// (μ = 0.6), a 3 kg, 0.15 m bucket on a 1 kg shelf welded near its top (so a composite, solved by the general solver).
/// Returns the world, the ladder, the shelf and the bucket, and the ladder's foot and top.
fn ladder() -> (World, [BodyId; 3], DVec3, DVec3) {
    let mut w = World::default();
    ground(&mut w);
    let theta = (1.0_f64 / 0.9).atan();
    let (s, c) = (theta.sin(), theta.cos());
    let turn = DQuat::from_rotation_z(theta);
    let centre = DVec3::new(0.0, 1.5 * s + 0.025 * c, 0.0);
    let ladder = body(&mut w, DVec3::new(3.0, 0.05, 0.3), 20.0, Pose::new(centre, turn));
    let foot = centre + turn * DVec3::new(-1.5, -0.025, 0.0);
    let top = centre + turn * DVec3::new(1.5, -0.025, 0.0);
    let slick = Material { friction: 0.0, ..Material::STEEL };
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(1.0, 4.0, 2.0)),
        slick,
        Pose::at(DVec3::new(top.x + 0.5, 2.0, 0.0)),
    ))
    .unwrap();
    let peg = centre + turn * DVec3::new(1.2, 0.025, 0.0);
    let shelf_size = DVec3::new(0.24, 0.02, 0.3);
    let shelf = body(&mut w, shelf_size, 1.0, Pose::at(peg + DVec3::new(-0.12, -0.01, 0.0)));
    let d = super::joint_here(&w, JointKind::Fixed, ladder, shelf, peg, DVec3::X);
    w.add_joint(ladder, shelf, &d).unwrap();
    let bucket = body(&mut w, DVec3::splat(0.15), 3.0, Pose::at(peg + DVec3::new(-0.12, 0.075, 0.0)));
    (w, [ladder, shelf, bucket], foot, top)
}

/// The round 21 review, finding 1 (friction). The ladder of [`ladder`], all asleep. Filling the bucket at 0.99 % a
/// second moves the friction its foot needs: with the wall frictionless the statics are determinate,
/// `N_w y_w = Σ m g (x − x_foot)` and `F = N_w` against `μ Σ m g` (Hibbeler, *Statics*, section 8.2, the ladder). The
/// check read the foot's friction ratio from sleep (0.83 here) under any load. The ladder must never be asleep once its
/// foot needs its whole cone, run to 1.02 of it.
#[test]
fn a_slow_pour_wakes_a_ladder_whose_foot_nears_its_friction() {
    let (mut w, [ladder, shelf, bucket], foot, top) = ladder();
    let size = DVec3::splat(0.15);
    let mut m = 3.0;
    for _ in 0..240 * 3 {
        w.step();
    }
    assert!(w.is_asleep(ladder) && w.is_asleep(bucket), "the ladder did not fall asleep");
    let x = |b: BodyId| w.pose(b).unwrap().position.x - foot.x;
    let (xl, xs, xb) = (x(ladder), x(shelf), x(bucket));
    let need = |m: f64| (20.0 * xl + 1.0 * xs + m * xb) / ((top.y - foot.y) * 0.6 * (21.0 + m));
    assert!(need(m) < 0.86, "the foot needs {} of its cone at the start", need(m));
    while need(m) < 1.02 {
        m = pour_step(&mut w, bucket, m, size, 0.0099);
        assert!(!w.is_asleep(ladder) || need(m) < 1.0, "asleep with the foot needing {} of its cone ({m} kg)", need(m));
    }
}

/// The ladder of [`ladder`] held awake (its bucket's mass set every step, unchanged), its foot needing 0.83 of its
/// friction cone: it must hold, as the statics say (Hibbeler, *Statics*, section 8.2). It slid steadily once awake,
/// 0.45 mm/s along x and 0.40 down (#96). Over 4 s after it has settled, its centre moves under 10 µm (measured
/// 2.3e-11 m). Poured or drained at 0.4 % a second it moves 0.1 µm/s one way or the other: the contacts' own give
/// under the changing load, which follows the load back.
#[test]
fn a_ladder_its_foot_friction_holds_does_not_creep() {
    let (mut w, [ladder, _, bucket], _, _) = ladder();
    let size = DVec3::splat(0.15);
    let put = w.pose(ladder).unwrap().position;
    for _ in 0..240 * 2 {
        pour_step(&mut w, bucket, 3.0, size, 0.0);
    }
    let start = w.pose(ladder).unwrap().position;
    assert!((start - put).length() < 0.01, "the ladder's centre stands at {start}, put at {put}");
    for _ in 0..240 * 4 {
        pour_step(&mut w, bucket, 3.0, size, 0.0);
        assert!(!w.is_asleep(ladder), "the ladder fell asleep");
    }
    let moved = (w.pose(ladder).unwrap().position - start).length();
    assert!(moved < 1e-5, "the ladder's centre moved {moved} m in 4 s");
    assert_eq!(w.faults(), 0);
}
