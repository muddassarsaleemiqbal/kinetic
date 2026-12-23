//! Tough members bend before they break (`world/yielding.rs`, plan 1.25). Each test's hand value is the rigid-plastic
//! hinge's: turned through `θ` it takes the work `M_p θ + ½ H θ²`, hardening by `H` from `W_pl f_y` to `W_pl f_u` at the
//! turn it ruptures at (Neal, *The Plastic Methods of Structural Analysis*, 3rd ed., 1977, ch. 1).

use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::joint_here;
use crate::{
    BodyDesc, BodyId, Ductility, JointId, JointKind, Material, Member, Pose, Section, Settings, Shape, Unheld, World,
};

const G: f64 = 9.806_65;
/// The lump's side, m.
const SIDE: f64 = 0.2;

fn member(side: f64) -> Member {
    let s = Meters::new(side);
    Member { section: Section::Rectangle { y: s, z: s }, material: Material::STEEL }
}

fn cube(w: &mut World, at: DVec3) -> BodyId {
    w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(SIDE)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A 62.8 kg steel lump held 1 m out from a wall by a square steel bar `side` across, rigid but where it is welded in,
/// and what that weld takes: its plastic moment and its hardening.
fn cantilever(side: f64) -> (World, BodyId, JointId, [f64; 3]) {
    let mut w = World::new(Settings::default());
    let wall = Shape::cuboid(DVec3::splat(0.4));
    let wall = w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 3.0, 0.0)))).unwrap();
    let lump = cube(&mut w, DVec3::new(1.0, 3.0, 0.0));
    let desc = joint_here(&w, JointKind::Fixed, wall, lump, DVec3::new(0.0, 3.0, 0.0), DVec3::X);
    let weld = w.add_joint(wall, lump, &desc.with_member(member(side))).unwrap();
    let plastic = side.powi(3) / 4.0;
    let (fresh, last) = (plastic * 355e6, plastic * 470e6);
    (w, lump, weld, [SIDE.powi(3) * 7850.0 * G, fresh, (last - fresh) / 0.2])
}

/// A lump whose weight bends its bar past its plastic moment (616 N·m on 562) falls until the bar's work is its own,
/// `m g L sin θ = M_p θ + ½ H θ²`, 6.6°, and stays there: hardened, the bar holds it. As a brittle weld it broke at once,
/// its elastic outer fibre past its ultimate.
#[test]
fn a_loaded_bar_bends_until_its_work_is_the_falls_and_keeps_the_bend() {
    let (mut w, lump, weld, [weight, hold, harden]) = cantilever(0.0185);
    let mut brittle = w.clone();
    for _ in 0..5 {
        brittle.step();
    }
    assert!(brittle.is_broken(weld));
    assert!(w.set_joint_ductility(weld, Some(Ductility::S355)));
    let mut hand = 0.1;
    for _ in 0..50 {
        hand -= (weight * f64::sin(hand) - hold * hand - 0.5 * harden * hand * hand)
            / (weight * f64::cos(hand) - hold - harden * hand);
    }
    let mut turned = false;
    for _ in 0..240 {
        w.step();
        turned |= w.is_yielding(weld);
    }
    let bent = w.joint_bend(weld).unwrap();
    let turn = bent.turn.length();
    assert!(turned && !w.is_yielding(weld) && !w.is_broken(weld));
    assert!((turn / hand - 1.0).abs() < 0.01, "turned {turn} rad, {hand} by hand");
    let work = weight * f64::sin(turn);
    assert!((bent.work / work - 1.0).abs() < 0.01, "{} J for the {work} J fallen", bent.work);
    // It stands where it was bent to, and its bar's stress is one it can carry.
    let at = w.pose(lump).unwrap().position;
    assert!((at - DVec3::new(turn.cos(), 3.0 - turn.sin(), 0.0)).length() < 1e-6, "{at}");
    let stress = w.joint_stress(weld).unwrap();
    assert!(stress.utilisation < 1.0 && stress.yielded, "{stress:?}");
}

/// Past what it hardens to (616 N·m on 481) the bar bends on until its outer fibre ruptures, at 0.2 rad, and drops the
/// lump.
#[test]
fn an_overloaded_bar_ruptures_at_its_turn() {
    let (mut w, _, weld, [_, hold, harden]) = cantilever(0.016);
    assert!(w.set_joint_ductility(weld, Some(Ductility::S355)));
    let mut last = w.joint_bend(weld).unwrap();
    for _ in 0..240 {
        w.step();
        match w.joint_bend(weld) {
            Some(b) => last = b,
            None => break,
        }
    }
    assert!(w.is_broken(weld));
    let turn = last.turn.length();
    assert!((0.17..0.2).contains(&turn), "{turn}");
    let work = hold * turn + 0.5 * harden * turn * turn;
    assert!((last.work / work - 1.0).abs() < 0.01, "{} J, {work} by hand", last.work);
}

/// Two lumps welded by a bar a metre long, each with another welded on, free in space, one spun and one still at the
/// start; what they have together: mass, centre, momentum and angular momentum about the centre.
fn totals(w: &World, bodies: &[BodyId]) -> [DVec3; 3] {
    let m = SIDE.powi(3) * 7850.0;
    let each: Vec<_> = bodies.iter().map(|&b| (w.pose(b).unwrap().position, w.velocity(b).unwrap())).collect();
    let n = f64::from(u32::try_from(bodies.len()).unwrap());
    let centre = each.iter().map(|(p, _)| *p).sum::<DVec3>() / n;
    let linear = each.iter().map(|(_, (v, _))| *v * m).sum::<DVec3>();
    let spin = each.iter().map(|(p, (v, s))| (*p - centre).cross(*v * m) + *s * (m * SIDE * SIDE / 6.0)).sum::<DVec3>();
    [centre, linear, spin]
}

fn free_pair() -> (World, Vec<BodyId>, JointId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let bodies: Vec<_> = [(-0.5, 0.0), (-0.5, SIDE), (0.5, 0.0), (0.5, SIDE)]
        .into_iter()
        .map(|(x, z)| cube(&mut w, DVec3::new(x, 0.0, z)))
        .collect();
    let mut weld = |a: usize, b: usize, at: DVec3, m: Option<Member>| {
        let mut desc = joint_here(&w, JointKind::Fixed, bodies[a], bodies[b], at, DVec3::X);
        desc.member = m;
        w.add_joint(bodies[a], bodies[b], &desc).unwrap()
    };
    weld(0, 1, DVec3::new(-0.5, 0.0, 0.1), None);
    weld(2, 3, DVec3::new(0.5, 0.0, 0.1), None);
    let bar = weld(1, 2, DVec3::new(0.0, 0.0, 0.1), Some(member(0.02)));
    (w, bodies, bar)
}

/// Folded by a push on each side, the pair's bar turns between two groups of welded lumps; from the push's end their
/// momentum, their angular momentum and their centre's flight are what they were, through the turning and the fixing.
#[test]
fn a_bar_bending_in_flight_moves_no_momentum() {
    let (mut w, bodies, bar) = free_pair();
    assert!(w.set_joint_ductility(bar, Some(Ductility::S355)));
    for _ in 0..4 {
        // Both sides pushed the same way past their outer ends: folded about the bar between them.
        for (b, out) in [(1, -0.4), (2, 0.4)] {
            let pose = w.pose(bodies[b]).unwrap();
            w.apply_force(bodies[b], DVec3::new(100.0, 2.2e3, 1.1e3), pose.transform_point(DVec3::X * out));
        }
        w.step();
    }
    assert!(w.is_yielding(bar));
    let [from, linear, spin] = totals(&w, &bodies);
    let mass = 4.0 * SIDE.powi(3) * 7850.0;
    let steps = 60;
    for _ in 0..steps {
        w.step();
    }
    let turn = w.joint_bend(bar).unwrap().turn.length();
    assert!(!w.is_yielding(bar) && !w.is_broken(bar) && turn > 0.02, "turned {turn}");
    let [at, linear_now, spin_now] = totals(&w, &bodies);
    let flown = from + linear / mass * (f64::from(steps) * w.settings().step.value());
    assert!((at - flown).length() < 1e-9, "{at} against {flown}");
    assert!((linear_now - linear).length() < 1e-9 * linear.length());
    assert!((spin_now - spin).length() < 1e-6 * spin.length(), "{spin_now} against {spin}");
}

/// A world saved while a bar turns goes on as the one it was saved from, bit for bit.
#[test]
fn a_turning_bar_is_saved_whole() {
    let (mut w, _, weld, _) = cantilever(0.0185);
    assert!(w.set_joint_ductility(weld, Some(Ductility::S355)));
    while !w.is_yielding(weld) {
        w.step();
    }
    w.step();
    let mut back = World::restore(&w.save().unwrap()).unwrap();
    for _ in 0..120 {
        w.step();
        back.step();
    }
    let text = |w: &World| {
        let mut out = String::new();
        w.write_state(&mut out).unwrap();
        out
    };
    assert_eq!(text(&w), text(&back));
}

/// Bent by hand, a pair in flight keeps its centre, its momenta and its turning as a whole; one side turned by the bend
/// against the other. A bar hung from a wall moves its lump by just the bend.
#[test]
fn a_joints_frame_bent_by_hand_moves_no_centre() {
    let (mut w, bodies, bar) = free_pair();
    for b in &bodies {
        w.apply_force(*b, DVec3::new(10.0, 4.0, 90.0), DVec3::new(0.3, 0.2, 0.1));
    }
    w.step();
    let [at, linear, spin] = totals(&w, &bodies);
    let was = bodies.iter().map(|&b| w.pose(b).unwrap().rotation).collect::<Vec<_>>();
    let bend = Pose { position: DVec3::new(0.002, 0.0, 0.0), rotation: DQuat::from_axis_angle(DVec3::Y, 0.05) };
    assert!(w.bend_joint(bar, &bend));
    let [at_now, linear_now, spin_now] = totals(&w, &bodies);
    assert!((at_now - at).length() < 1e-12 && (linear_now - linear).length() < 1e-9 * linear.length());
    assert!((spin_now - spin).length() < 1e-9 * spin.length(), "{spin_now} against {spin}");
    let turned = |i: usize| w.pose(bodies[i]).unwrap().rotation * was[i].inverse();
    // Two alike, they turn apart by the bend: half of it each way, less what each side's own inertia keeps.
    let apart = (turned(3) * turned(0).inverse()).to_scaled_axis().length();
    assert!((apart - 0.05).abs() < 1e-9, "{apart}");
    let (left, right) = (turned(0).to_scaled_axis(), turned(3).to_scaled_axis());
    assert!((left + right).length() < 1e-4, "{left} {right}");

    let (mut w, lump, weld, _) = cantilever(0.05);
    let root = DVec3::new(0.0, 3.0, 0.0);
    assert!(w.bend_joint(weld, &Pose { position: DVec3::ZERO, rotation: DQuat::from_axis_angle(DVec3::Z, -0.1) }));
    let hand = root + DQuat::from_axis_angle(DVec3::Z, -0.1) * DVec3::X;
    assert!((w.pose(lump).unwrap().position - hand).length() < 1e-12);
    assert!(!w.bend_joint(weld, &Pose { position: DVec3::NAN, rotation: DQuat::IDENTITY }) && w.refused() == 1);
}

/// A lump 4 m out from a wall on an I-beam 200 mm deep, hung a little more than the beam carries with nothing to hold it sideways, tips it over: the lump goes aside further than down. The same beam held all along
/// stands without a bend.
#[test]
fn a_beam_nothing_holds_sideways_goes_over() {
    let m = Meters::new;
    let member = Member {
        section: Section::I { depth: m(0.2), width: m(0.06), web: m(0.0056), flange: m(0.0085) },
        material: Material::STEEL,
    };
    let unheld = Unheld::cantilever(m(4.0));
    let (_, beam) = member.unbraced(&unheld).unwrap();
    let carries = beam.resistance(kn_structure::Curve::B).value();
    let run = |free: bool| {
        let mut w = World::new(Settings::default());
        let wall = Shape::cuboid(DVec3::splat(0.4));
        let wall =
            w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 3.0, 0.0)))).unwrap();
        let side = f64::cbrt(1.05 * carries / (4.0 * G * 7850.0));
        let lump = Shape::cuboid(DVec3::splat(side));
        let lump = w.add_body(&BodyDesc::dynamic(lump, Material::STEEL, Pose::at(DVec3::new(4.0, 3.0, 0.0)))).unwrap();
        let desc = joint_here(&w, JointKind::Fixed, wall, lump, DVec3::new(0.0, 3.0, 0.0), DVec3::X);
        let weld = w.add_joint(wall, lump, &desc.with_member(member)).unwrap();
        assert!(!w.set_joint_unheld(weld, Some(unheld)), "not tough yet");
        assert!(w.set_joint_ductility(weld, Some(Ductility::S355)));
        assert!(!free || w.set_joint_unheld(weld, Some(unheld)));
        for _ in 0..720 {
            w.step();
        }
        assert!(!w.is_broken(weld) && !w.is_yielding(weld), "{:?} {:?}", w.joint_bend(weld), w.joint_stress(weld));
        (w.pose(lump).unwrap().position - DVec3::new(4.0, 3.0, 0.0), w.joint_bend(weld).unwrap())
    };
    let (moved, bent) = run(true);
    assert!(bent.roll != 0.0 && moved.y < -0.05 && moved.z.abs() > 1.2 * -moved.y, "{moved} {bent:?}");
    let (still, straight) = run(false);
    assert!(still.length() < 1e-6 && straight.roll == 0.0 && straight.work == 0.0, "{still} {straight:?}");
}
