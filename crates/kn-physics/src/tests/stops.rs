//! Joint stops: a stop's row is there whenever the step could reach the stop.

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, JointKind, JointMotion, Material, Pose, Settings, Shape, World};

/// The round 15 review's finding 5: two equal steel rotors, each hinged about x to its own post, geared 1:1 the same
/// way, no gravity; the first at rest with its upper stop at `stop`, the second turning at 57.6 rad/s (0.24 rad a 240
/// Hz step, under the 0.25 rad that splits a step). The first's free motion leaves it at zero, outside the stop
/// rows' 0.1 rad margin, so it had no stop row: the coupling took both to 28.8 rad/s and 0.12 rad, 0.01 rad past
/// the stop. A coupled joint keeps its stop rows: the first stays at or inside its stop from the first step, with
/// the stop just outside the margin and just inside it.
#[test]
fn a_coupling_does_not_turn_a_joint_past_its_stop() {
    use crate::{CouplingDesc, JointMotion};
    use kn_units::Radians;
    for stop in [0.11, 0.099] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let rotor = |w: &mut World, z: f64, limits: Option<[Radians; 2]>, spin: f64| {
            let at = DVec3::new(0.0, 2.0, z);
            let post = Shape::cuboid(DVec3::splat(0.1));
            let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at - DVec3::X * 0.2))).unwrap();
            let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
            let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
            desc.angular_velocity = DVec3::X * spin;
            let body = w.add_body(&desc).unwrap();
            let d = super::joint_here(w, JointKind::Hinge { limits }, post, body, at - DVec3::X * 0.1, DVec3::X);
            w.add_joint(post, body, &d).unwrap()
        };
        let a = rotor(&mut w, 0.0, Some([Radians::new(-1.0), Radians::new(stop)]), 0.0);
        let b = rotor(&mut w, 1.0, None, 57.6);
        w.add_coupling(&CouplingDesc { terms: vec![(a, 1.0), (b, -1.0)] }).unwrap();
        for n in 0..4 {
            w.step();
            let Some(JointMotion::Turning { angle, .. }) = w.joint_motion(a) else { panic!("not a hinge") };
            assert!(angle.value() <= stop + 1e-9, "stop {stop}, step {n}: the first rotor at {} rad", angle.value());
        }
    }
}

/// The round 16 review's finding 4: a coupling also moves the joints it does not name. Three frictionless 0.1 m
/// carriages in no gravity, sliding along x: A (1 kg) on a fixed post, its upper stop at `stop`; B (1 kg) on A; C
/// (4 kg) on a post of its own, moving at −57.6 m/s. B's travel on A is geared 1:1 to C's. A and B start at rest, so
/// their momentum stays zero (`v_A = −q̇_B / 2`), B's travel has an effective mass of 0.5 kg, and the coupling takes
/// both to −51.2 m/s: A would move 0.1067 m in the first 240 Hz step. Its own free motion leaves it at zero, outside
/// the stop rows' 0.1 m margin, and only B's joint is the coupling's, so A had no stop row and passed it. A stays at
/// or inside its stop from the first step, the stop just outside the margin and just inside it, and the ratio holds.
#[test]
fn a_coupling_does_not_drive_another_joint_past_its_stop() {
    use crate::{CouplingDesc, JointMotion};
    for stop in [0.105, 0.099] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let ice = |kg: f64| Material {
            density: kn_units::KilogramsPerCubicMeter::new(kg / 1e-3),
            friction: 0.0,
            ..Material::STEEL
        };
        let post = |w: &mut World, at: DVec3| {
            w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap()
        };
        let cart = |w: &mut World, at: DVec3, kg: f64, v: f64| {
            let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), ice(kg), Pose::at(at));
            d.velocity = DVec3::X * v;
            w.add_body(&d).unwrap()
        };
        let slide = |w: &mut World, a, b, at: DVec3, limits: Option<[Meters; 2]>| {
            let d = super::joint_here(w, JointKind::Slider { limits }, a, b, at, DVec3::X);
            w.add_joint(a, b, &d).unwrap()
        };
        let (p, q) = (post(&mut w, DVec3::new(0.0, 2.0, 0.0)), post(&mut w, DVec3::new(0.0, 2.0, 2.0)));
        let a = cart(&mut w, DVec3::new(0.0, 2.0, 0.5), 1.0, 0.0);
        let b = cart(&mut w, DVec3::new(0.0, 2.0, 1.0), 1.0, 0.0);
        let c = cart(&mut w, DVec3::new(0.0, 2.0, 2.5), 4.0, -57.6);
        for body in [p, q, a, b, c] {
            w.set_group(body, 1);
        }
        let ja = slide(&mut w, p, a, DVec3::new(0.0, 2.0, 0.25), Some([Meters::new(-1.0), Meters::new(stop)]));
        let jb = slide(&mut w, a, b, DVec3::new(0.0, 2.0, 0.75), None);
        let jc = slide(&mut w, q, c, DVec3::new(0.0, 2.0, 2.25), None);
        w.add_coupling(&CouplingDesc { terms: vec![(jb, 1.0), (jc, -1.0)] }).unwrap();
        let travel = |w: &World, j| match w.joint_motion(j) {
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => f64::NAN,
        };
        for n in 0..4 {
            w.step();
            let (xa, xb, xc) = (travel(&w, ja), travel(&w, jb), travel(&w, jc));
            assert!(xa <= stop + 1e-9, "stop {stop}, step {n}: A at {xa} m");
            assert!((xb - xc).abs() < 1e-9, "stop {stop}, step {n}: B at {xb} m, C at {xc} m");
        }
    }
}

/// The two-coupling rig of [`two_couplings_do_not_drive_a_joint_past_its_stop`] (the round 18 review, finding 2):
/// carriage A (4 kg) on a post, its upper stop at `stop`; riders B and C (1 kg each) on A; D and E (1000 kg each) on
/// posts of their own, moving at `-v`, B's travel geared 1:1 to D's and C's to E's (`both`; else only B's). Heavy
/// against the riders, D and E act as velocity sources, so the couplings' pushes on A add: one carries A at about
/// `v / 5`, two at `v / 3`. Returns the world and A's slider.
fn two_coupled(stop: f64, v: f64, both: bool) -> (World, crate::JointId) {
    use crate::CouplingDesc;
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    // A carriage of `kg` as a cube of side 0.1 m, or 0.5 m past 10 kg (a density no material has otherwise).
    let side = |kg: f64| if kg > 10.0 { 0.5 } else { 0.1 };
    let ice = |kg: f64| Material {
        density: kn_units::KilogramsPerCubicMeter::new(kg / (side(kg) * side(kg) * side(kg))),
        friction: 0.0,
        ..Material::STEEL
    };
    let post = |w: &mut World, at: DVec3| {
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap()
    };
    let cart = |w: &mut World, at: DVec3, kg: f64, v: f64| {
        let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side(kg))), ice(kg), Pose::at(at));
        d.velocity = DVec3::X * v;
        w.add_body(&d).unwrap()
    };
    let slide = |w: &mut World, a, b, at: DVec3, limits: Option<[Meters; 2]>| {
        let d = super::joint_here(w, JointKind::Slider { limits }, a, b, at, DVec3::X);
        w.add_joint(a, b, &d).unwrap()
    };
    let y = 2.0;
    let (p, q, r) = (
        post(&mut w, DVec3::new(0.0, y, 0.0)),
        post(&mut w, DVec3::new(0.0, y, 3.0)),
        post(&mut w, DVec3::new(0.0, y, 4.0)),
    );
    let a = cart(&mut w, DVec3::new(0.0, y, 0.5), 4.0, 0.0);
    let b = cart(&mut w, DVec3::new(0.0, y, 1.0), 1.0, 0.0);
    let c = cart(&mut w, DVec3::new(0.0, y, 1.5), 1.0, 0.0);
    let d = cart(&mut w, DVec3::new(0.0, y, 3.5), 1000.0, -v);
    let e = cart(&mut w, DVec3::new(0.0, y, 4.5), 1000.0, if both { -v } else { 0.0 });
    for body in [p, q, r, a, b, c, d, e] {
        w.set_group(body, 1);
    }
    let ja = slide(&mut w, p, a, DVec3::new(0.0, y, 0.25), Some([Meters::new(-1.0), Meters::new(stop)]));
    let jb = slide(&mut w, a, b, DVec3::new(0.0, y, 0.75), None);
    let jc = slide(&mut w, a, c, DVec3::new(0.0, y, 1.25), None);
    let jd = slide(&mut w, q, d, DVec3::new(0.0, y, 3.25), None);
    let je = slide(&mut w, r, e, DVec3::new(0.0, y, 4.25), None);
    w.add_coupling(&CouplingDesc { terms: vec![(jb, 1.0), (jd, -1.0)] }).unwrap();
    if both {
        w.add_coupling(&CouplingDesc { terms: vec![(jc, 1.0), (je, -1.0)] }).unwrap();
    }
    (w, ja)
}

/// The round 17 review, risk 4, and the round 18 review, finding 2: couplings' reaches add. Two couplings on one
/// tree, each carrying carriage A 0.7 of the way to its stop in a substep (0.15 m away, outside the stop rows' 0.1 m
/// margin): alone each leaves A short of it; together, with no stop, they carry it past (the rig is checked to); with
/// the stop, A stays at or inside it, from the first step. It ended step 0 1.6e-4 m past and step 1 1.1e-3 m (#92)
/// while a screen decided which stops a coupling could reach; every joint in an island with a coupling now has its
/// stop rows (round 21, the round 20 review's finding 6).
#[test]
fn two_couplings_do_not_drive_a_joint_past_its_stop() {
    use crate::JointMotion;
    let (stop, h) = (0.15, 1.0 / 240.0);
    let travel = |w: &World, j| match w.joint_motion(j) {
        Some(JointMotion::Sliding { travel, .. }) => travel.value(),
        _ => f64::NAN,
    };
    // One coupling alone, at the speed that carries A 0.7 of the way in a step: its speed and A's are in proportion.
    let (mut one, ja) = two_coupled(10.0, 10.0, false);
    one.step();
    let per = travel(&one, ja) / 10.0;
    let v = 0.7 * stop / per;
    let (mut one, ja) = two_coupled(10.0, v, false);
    one.step();
    let alone = travel(&one, ja);
    assert!((alone / stop - 0.7).abs() < 0.01, "one coupling carried A {alone} m in a step ({} m/s)", alone / h);
    let (mut free, ja) = two_coupled(10.0, v, true);
    free.step();
    let both = travel(&free, ja);
    assert!(both > stop * 1.1, "the rig: two couplings with no stop carried A only {both} m in a step");
    let (mut w, ja) = two_coupled(stop, v, true);
    for n in 0..4 {
        w.step();
        let x = travel(&w, ja);
        assert!(x <= stop + 1e-9, "step {n}: A at {x} m, past its stop at {stop} m ({v} m/s each)");
    }
}

/// The round 19 review's rigs, findings 5 and 6: parallel sliders, no gravity, one substep a step. Carriage A (1 kg)
/// on a post, its upper stop `gap` ahead (none if `None`); B (1 kg) on A; X (1 kg, with `x`) and D (1000 kg) on posts
/// of their own. A and B start at `v` (B still on A), D at `vd`. With `x`, B + 10 X − 10 D and B − 10 X − 10 D are
/// held at zero rate; else B − 10 D. Returns the world and A's slider.
fn review19_rig(gap: Option<f64>, x: bool, v: f64, vd: f64) -> (World, crate::JointId) {
    use crate::CouplingDesc;
    let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps: 1, ..Settings::default() });
    let side = |kg: f64| if kg > 10.0 { 0.5 } else { 0.1 };
    let ice = |kg: f64| Material {
        density: kn_units::KilogramsPerCubicMeter::new(kg / (side(kg) * side(kg) * side(kg))),
        friction: 0.0,
        ..Material::STEEL
    };
    let post = |w: &mut World, at: DVec3| {
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap()
    };
    let cart = |w: &mut World, at: DVec3, kg: f64, v: f64| {
        let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side(kg))), ice(kg), Pose::at(at));
        d.velocity = DVec3::X * v;
        w.add_body(&d).unwrap()
    };
    let slide = |w: &mut World, a, b, at: DVec3, limits: Option<[Meters; 2]>| {
        let d = super::joint_here(w, JointKind::Slider { limits }, a, b, at, DVec3::X);
        w.add_joint(a, b, &d).unwrap()
    };
    let y = 2.0;
    let (p, q, r) = (
        post(&mut w, DVec3::new(0.0, y, 0.0)),
        post(&mut w, DVec3::new(0.0, y, 3.0)),
        post(&mut w, DVec3::new(0.0, y, 4.0)),
    );
    let a = cart(&mut w, DVec3::new(0.0, y, 0.5), 1.0, v);
    let b = cart(&mut w, DVec3::new(0.0, y, 1.0), 1.0, v);
    let xb = cart(&mut w, DVec3::new(0.0, y, 3.5), 1.0, 0.0);
    let d = cart(&mut w, DVec3::new(0.0, y, 4.5), 1000.0, vd);
    for body in [p, q, r, a, b, xb, d] {
        w.set_group(body, 1);
    }
    let limits = gap.map(|g| [Meters::new(-1.0), Meters::new(g)]);
    let ja = slide(&mut w, p, a, DVec3::new(0.0, y, 0.25), limits);
    let jb = slide(&mut w, a, b, DVec3::new(0.0, y, 0.75), None);
    let jx = slide(&mut w, q, xb, DVec3::new(0.0, y, 3.25), None);
    let jd = slide(&mut w, r, d, DVec3::new(0.0, y, 4.25), None);
    if x {
        w.add_coupling(&CouplingDesc { terms: vec![(jb, 1.0), (jx, 10.0), (jd, -10.0)] }).unwrap();
        w.add_coupling(&CouplingDesc { terms: vec![(jb, 1.0), (jx, -10.0), (jd, -10.0)] }).unwrap();
    } else {
        w.add_coupling(&CouplingDesc { terms: vec![(jb, 1.0), (jd, -10.0)] }).unwrap();
    }
    (w, ja)
}

fn sliding(w: &World, j: crate::JointId) -> (f64, f64) {
    match w.joint_motion(j) {
        Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
        _ => (f64::NAN, f64::NAN),
    }
}

/// The round 19 review, finding 5: two couplings whose responses oppose (their cross term −97.9 against diagonals of
/// 102.1) push together far harder than either alone: with D at −8 m/s they carry A 0.1587 m in a step with no stop
/// (the rig is checked to), where the screen's sum of their lone pushes read 0.0065 m, short of the stop 0.12 m ahead
/// and outside the stop rows' margin, so the stop had no row. A stays at or inside its stop from the first step.
#[test]
fn opposed_couplings_do_not_drive_a_joint_past_its_stop() {
    let (mut free, ja) = review19_rig(None, true, 0.0, -8.0);
    free.step();
    let (reach, _) = sliding(&free, ja);
    assert!((reach - 0.15873).abs() < 1e-4, "the rig: with no stop A went {reach} m in a step");
    let (mut w, ja) = review19_rig(Some(0.12), true, 0.0, -8.0);
    for n in 0..4 {
        w.step();
        let (x, _) = sliding(&w, ja);
        assert!(x <= 0.12 + 1e-9, "step {n}: A at {x} m, past its stop at 0.12 m");
    }
}

/// The round 19 review, finding 6: a coupled joint's stop row is read with the free motion's drift, as every row is.
/// A and B at 10 m/s and D at −6 m/s under B − 10 D carry A 0.1607 m in a step at 38.57 m/s, short of a stop 0.17 m
/// ahead; its free motion alone leaves it 0.128 m short, and the stop's row, read without the drift, capped A at
/// 30.8 m/s and braked it. With the stop, A's first step is the same as without, to 1e-9.
#[test]
fn a_stop_the_screen_adds_does_not_brake_a_joint_short_of_it() {
    let (mut free, ja) = review19_rig(None, false, 10.0, -6.0);
    free.step();
    let (x0, v0) = sliding(&free, ja);
    assert!(x0 < 0.17 && x0 > 0.15, "the rig: with no stop A went {x0} m in a step");
    let (mut w, ja) = review19_rig(Some(0.17), false, 10.0, -6.0);
    w.step();
    let (x, v) = sliding(&w, ja);
    assert!((x - x0).abs() < 1e-9 && (v - v0).abs() < 1e-9, "A at {x} m, {v} m/s; with no stop {x0} m, {v0} m/s");
}

/// The round 19 review, finding 8: the two-coupling rig of `two_couplings_do_not_drive_a_joint_past_its_stop` is
/// checked on its own: one coupling carries A 0.7 of the way to the stop in a step, and two with no stop carry it past.
#[test]
fn two_couplings_carry_a_carriage_further_than_one() {
    let (stop, h) = (0.15, 1.0 / 240.0);
    let (mut one, ja) = two_coupled(10.0, 10.0, false);
    one.step();
    let per = sliding(&one, ja).0 / 10.0;
    let v = 0.7 * stop / per;
    let (mut one, ja) = two_coupled(10.0, v, false);
    one.step();
    let alone = sliding(&one, ja).0;
    assert!((alone / stop - 0.7).abs() < 0.01, "one coupling carried A {alone} m in a step ({} m/s)", alone / h);
    let (mut free, ja) = two_coupled(10.0, v, true);
    free.step();
    let both = sliding(&free, ja).0;
    assert!(both > stop * 1.1, "two couplings with no stop carried A only {both} m in a step");
}

/// The round 20 review, finding 6: carriage P (1 kg) and carriage A (1 kg) each slide along x on a post of its own, A's
/// upper stop `gap` ahead, the two joined by a ball between them (a loop: each is its own tree); D (1000 kg) on a third
/// post moves at 8 m/s, and P − 10 D is held at zero rate, so the coupling drives P to about 67 m/s and the ball
/// carries A with it. A is in neither of the coupling's trees and its own rate is zero, so a screen that read the
/// coupled trees alone gave its stop no row. Returns the world and A's slider.
fn looped_rig(gap: Option<f64>) -> (World, crate::JointId) {
    use crate::CouplingDesc;
    let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps: 1, ..Settings::default() });
    let ice = |kg: f64, side: f64| Material {
        density: kn_units::KilogramsPerCubicMeter::new(kg / (side * side * side)),
        friction: 0.0,
        ..Material::STEEL
    };
    let y = 2.0;
    let mut posts = Vec::new();
    for z in [0.0, 1.0, 4.0] {
        posts.push(
            w.add_body(&BodyDesc::fixed(
                Shape::cuboid(DVec3::splat(0.1)),
                Material::STEEL,
                Pose::at(DVec3::new(0.0, y, z)),
            ))
            .unwrap(),
        );
    }
    let cart = |w: &mut World, z: f64, kg: f64, side: f64, v: f64| {
        let mut d =
            BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), ice(kg, side), Pose::at(DVec3::new(0.0, y, z)));
        d.velocity = DVec3::X * v;
        w.add_body(&d).unwrap()
    };
    let p = cart(&mut w, 0.25, 1.0, 0.1, 0.0);
    let a = cart(&mut w, 0.75, 1.0, 0.1, 0.0);
    let d = cart(&mut w, 4.5, 1000.0, 0.5, 8.0);
    for &body in posts.iter().chain(&[p, a, d]) {
        w.set_group(body, 1);
    }
    let slide = |w: &mut World, post, cart, z: f64, limits: Option<[Meters; 2]>| {
        let desc = super::joint_here(w, JointKind::Slider { limits }, post, cart, DVec3::new(0.0, y, z), DVec3::X);
        w.add_joint(post, cart, &desc).unwrap()
    };
    let jp = slide(&mut w, posts[0], p, 0.125, None);
    let ja = slide(&mut w, posts[1], a, 0.875, gap.map(|g| [Meters::new(-1.0), Meters::new(g)]));
    let jd = slide(&mut w, posts[2], d, 4.25, None);
    let ball = super::joint_here(&w, JointKind::Ball, p, a, DVec3::new(0.0, y, 0.5), DVec3::X);
    w.add_joint(p, a, &ball).unwrap();
    w.add_coupling(&CouplingDesc { terms: vec![(jp, 1.0), (jd, -10.0)] }).unwrap();
    (w, ja)
}

/// The round 21 review, finding 6: [`looped_rig`]'s carriages with no coupling, P struck along x at 60 m/s by a free
/// 1,000 kg block (a contact: P's own free motion shows nothing coming). The ball carries A with P, more than 0.11 m in
/// the first 240 Hz step; with A's stop 0.11 m ahead, outside the stop rows' 0.1 m margin, A stays at or inside it at
/// every step.
#[test]
fn a_strike_does_not_carry_a_joint_past_its_stop_through_a_loop() {
    let rig = |gap: Option<f64>| {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps: 1, ..Settings::default() });
        let y = 2.0;
        let post = |w: &mut World, z: f64| {
            let shape = Shape::cuboid(DVec3::splat(0.1));
            w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(DVec3::new(0.0, y, z)))).unwrap()
        };
        let (pp, pa) = (post(&mut w, 0.0), post(&mut w, 1.0));
        let slick = Material { friction: 0.0, ..Material::STEEL };
        let cart = |w: &mut World, z: f64| {
            let shape = Shape::cuboid(DVec3::splat(0.1));
            let mass = 1.0 / 0.001;
            let m = Material { density: kn_units::KilogramsPerCubicMeter::new(mass), ..slick };
            w.add_body(&BodyDesc::dynamic(shape, m, Pose::at(DVec3::new(0.0, y, z)))).unwrap()
        };
        let (p, a) = (cart(&mut w, 0.25), cart(&mut w, 0.75));
        for b in [pp, pa, p, a] {
            w.set_group(b, 1);
        }
        let slide = |w: &mut World, post, cart, z: f64, limits: Option<[Meters; 2]>| {
            let desc = super::joint_here(w, JointKind::Slider { limits }, post, cart, DVec3::new(0.0, y, z), DVec3::X);
            w.add_joint(post, cart, &desc).unwrap()
        };
        slide(&mut w, pp, p, 0.125, None);
        let ja = slide(&mut w, pa, a, 0.875, gap.map(|g| [Meters::new(-1.0), Meters::new(g)]));
        let ball = super::joint_here(&w, JointKind::Ball, p, a, DVec3::new(0.0, y, 0.5), DVec3::X);
        w.add_joint(p, a, &ball).unwrap();
        let side = 0.5;
        let heavy = Material { density: kn_units::KilogramsPerCubicMeter::new(1000.0 / (side * side * side)), ..slick };
        let mut d =
            BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), heavy, Pose::at(DVec3::new(-0.3 - 1e-4, y, 0.25)));
        d.velocity = DVec3::X * 60.0;
        let block = w.add_body(&d).unwrap();
        w.ignore_contacts(block, a);
        w.ignore_contacts(block, pp);
        w.ignore_contacts(block, pa);
        (w, ja)
    };
    let (mut free, ja) = rig(None);
    free.step();
    let reach = sliding(&free, ja).0;
    assert!(reach > 0.11, "the rig: with no stop A went only {reach} m in its first step");
    let (mut w, ja) = rig(Some(0.11));
    for n in 0..4 {
        w.step();
        let (x, _) = sliding(&w, ja);
        assert!(x <= 0.11 + 1e-6, "step {n}: A at {x} m, past its stop at 0.11 m");
    }
}

/// The round 20 review, finding 6: the coupling carries A through the loop ball, 0.28 m in a 240 Hz step with no
/// stop (the rig is checked to); with its stop 0.12 m ahead, outside the stop rows' 0.1 m margin, A stays at or inside
/// it at every step.
#[test]
fn a_coupling_does_not_drive_a_joint_past_its_stop_through_a_loop() {
    let (mut free, ja) = looped_rig(None);
    free.step();
    let (reach, _) = sliding(&free, ja);
    assert!(reach > 0.2, "the rig: with no stop A went only {reach} m in a step");
    let (mut w, ja) = looped_rig(Some(0.12));
    for n in 0..4 {
        w.step();
        let (x, _) = sliding(&w, ja);
        assert!(x <= 0.12 + 1e-9, "step {n}: A at {x} m, past its stop at 0.12 m");
    }
}

/// A beam hinged to a thin pin along the pin's own axis, the pin hinged so to a post, both at their stops: the beam's 60 kg
/// press on its stop on the pin, and through the pin on the pin's own. The pin turns on 3.9e-6 kg·m², the beam on some 20,
/// so the beam's stop leaves next to nothing of its diagonal beside the pin's, and it was taken for the same row and left
/// out (decisions §1357): the beam was 1.3e-4 rad past its stop after one step, and went on. Both stay at their stops.
#[test]
fn a_beam_on_a_thin_pin_at_its_stop_stays_at_its_own() {
    use kn_units::Radians;
    let mut w = World::default();
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 5.0)))
        .unwrap();
    let pin = Shape::cuboid(DVec3::new(0.01, 0.01, 0.3));
    let pin = w.add_body(&BodyDesc::dynamic(pin, Material::STEEL, Pose::at(DVec3::new(0.0, 5.0, 0.2)))).unwrap();
    let beam = Shape::cuboid(DVec3::new(1.0, 0.1, 0.0765));
    let beam = w.add_body(&BodyDesc::dynamic(beam, Material::STEEL, Pose::at(DVec3::new(-0.5, 5.0, 0.4)))).unwrap();
    for (a, b) in [(post, pin), (pin, beam), (post, beam)] {
        w.ignore_contacts(a, b);
    }
    // The beam's weight, on −x, turns it up about z.
    let limits = Some([Radians::new(-1.0), Radians::new(0.0)]);
    let on = |w: &mut World, a, b, z| {
        let at = super::joint_here(w, JointKind::Hinge { limits }, a, b, DVec3::new(0.0, 5.0, z), DVec3::Z);
        w.add_joint(a, b, &at).unwrap()
    };
    let hinges = [on(&mut w, post, pin, 0.05), on(&mut w, pin, beam, 0.35)];
    for step in 0..480 {
        w.step();
        for (joint, whose) in hinges.into_iter().zip(["pin", "beam"]) {
            let Some(JointMotion::Turning { angle, .. }) = w.joint_motion(joint) else { unreachable!() };
            assert!(angle.value().abs() < 1e-6, "step {step}: the {whose} at {angle:?}, its stop at 0");
        }
    }
}
