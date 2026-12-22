//! What a stop is let hold through a free motion, against hand calculations: two bodies on sliders one above the
//! other, hung from the world, each on its lower stop.

use kn_body::{Pose, Sv};
use kn_math::DVec3;

use crate::{Held, HeldStop, JointDesc, JointKind, JointPos, Link, LinkDynamics, Parent, Stage, Tree};

const G: f64 = 9.806_65;
/// The upper slider's body, carrying the lower's, and the lower's, kg.
const MASSES: [f64; 2] = [3.0, 2.0];

/// The two sliders along y, their stops holding `pushes` (N, along y) with `floors` under them.
fn sliders(pushes: [f64; 2], floors: [f64; 2]) -> Tree {
    let links = MASSES
        .iter()
        .enumerate()
        .map(|(i, &mass)| Link {
            body: i,
            parent: if i == 0 { Parent::World(0) } else { Parent::Link(i - 1) },
            joint: Some((i, JointDesc::new(JointKind::Slider { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Y))),
            q: JointPos::Travel(0.0),
            qd: DVec3::ZERO,
            pose: Pose::IDENTITY,
            mass,
            inertia: DVec3::splat(0.1 * mass),
            added: kn_body::Si::ZERO,
            damping: kn_body::Si::ZERO,
            force: DVec3::ZERO,
            torque: DVec3::ZERO,
            v: Sv::ZERO,
            dyn_: LinkDynamics::default(),
            rk: Stage::default(),
            riders: Vec::new(),
            slide: None,
        })
        .collect();
    let held = pushes
        .into_iter()
        .zip(floors)
        .enumerate()
        .map(|(link, (push, floor))| Held {
            link,
            local: DVec3::ZERO,
            force: DVec3::ZERO,
            moment: DVec3::ZERO,
            tau: DVec3::new(push, 0.0, 0.0),
            joint: Some(link),
            stop: Some(HeldStop { floor }),
        })
        .collect();
    let mut t = Tree { links, held, ..Tree::default() };
    t.forward_kinematics(&[Pose::IDENTITY]);
    t
}

/// What the two stops held on average through a free motion of 1/240 s under `gravity` along y.
fn leaned(pushes: [f64; 2], floors: [f64; 2], gravity: f64) -> [f64; 2] {
    let mut t = sliders(pushes, floors);
    assert!(t.integrate_free(&[Pose::IDENTITY], DVec3::Y * gravity, 1.0 / 240.0));
    [0, 1].map(|i| t.held[i].tau.x)
}

/// Whatever was kept, a thousand times the weight after an impact or a tenth of it, each stop holds the weight on it:
/// `(m₁ + m₂) g` = 49.033 N and `m₂ g` = 19.613 N, and neither body moves.
#[test]
fn a_stop_holds_the_weight_on_it_whatever_was_kept() {
    let weights = [(MASSES[0] + MASSES[1]) * G, MASSES[1] * G];
    for kept in [weights, [5e4, 2e4], [5.0, 2.0]] {
        let held = leaned(kept, [0.0; 2], -G);
        assert!((held[0] - weights[0]).abs() < 1e-11 && (held[1] - weights[1]).abs() < 1e-11, "{held:?} N");
    }
    let mut t = sliders([5e4, 2e4], [0.0; 2]);
    assert!(t.integrate_free(&[Pose::IDENTITY], DVec3::Y * -G, 1.0 / 240.0));
    assert!(t.links.iter().all(|l| l.qd == DVec3::ZERO && l.q == JointPos::Travel(0.0)));
}

/// A joint that leaves its stop of itself is held by nothing, and by its floor where it has one: pushed on up by 30 N, the
/// upper leaves the lower behind, whose stop then pushes it along, `m₂ / (m₁ + m₂)` of it.
#[test]
fn a_joint_leaving_its_stop_is_let_go() {
    assert!(leaned([100.0, 50.0], [0.0; 2], G) == [0.0, 0.0]);
    let [a, b] = leaned([100.0, 50.0], [30.0, 0.0], G);
    assert!(
        (a - 30.0).abs() < 1e-12 && (b - 30.0 * MASSES[1] / (MASSES[0] + MASSES[1])).abs() < 1e-11,
        "{a} N and {b} N"
    );
}

/// A link on a joint `kind` about or along `axis`, its joint `at` from its parent's centre and `own` from its own.
fn link(body: usize, parent: Parent, mass: f64, spin: f64, desc: JointDesc) -> Link {
    let mut l = sliders([0.0; 2], [0.0; 2]).links.remove(0);
    let q = if matches!(desc.kind, JointKind::Hinge { .. }) { JointPos::Angle(0.0) } else { JointPos::Travel(0.0) };
    (l.body, l.parent, l.mass, l.inertia) = (body, parent, mass, DVec3::splat(spin));
    (l.joint, l.q) = (Some((body, desc)), q);
    l
}

/// A 2 kg bob on a slider along a 1 kg arm, let go level and held on the slider's outer stop by its swing, swings as the
/// one rigid pendulum the two then make, to rounding: the stop's push follows the swing at every stage and does no work.
/// The push at the bottom, by hand: `m (g + ω² d)`.
#[test]
fn a_bob_leaning_on_its_stop_swings_as_a_rigid_pendulum() {
    const ARM: (f64, f64, f64) = (1.0, 0.02, 0.3);
    const BOB: (f64, f64, f64) = (2.0, 0.01, 0.9);
    let h = 1.0 / 240.0;
    let (statics, g) = ([Pose::IDENTITY], DVec3::Y * -G);
    let hinge = |d: f64| JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::X * -d, DVec3::Z);
    let slider = JointDesc::new(JointKind::Slider { limits: None }, DVec3::X * (BOB.2 - ARM.2), DVec3::ZERO, DVec3::X);
    let links =
        vec![link(0, Parent::World(0), ARM.0, ARM.1, hinge(ARM.2)), link(1, Parent::Link(0), BOB.0, BOB.1, slider)];
    let mut jointed = Tree { links, ..Tree::default() };
    let mass = ARM.0 + BOB.0;
    let centre = (ARM.0 * ARM.2 + BOB.0 * BOB.2) / mass;
    let spin = ARM.1 + BOB.1 + ARM.0 * (ARM.2 - centre).powi(2) + BOB.0 * (BOB.2 - centre).powi(2);
    let links = vec![link(0, Parent::World(0), mass, spin, hinge(centre))];
    let mut rigid = Tree { links, ..Tree::default() };
    jointed.forward_kinematics(&statics);
    rigid.forward_kinematics(&statics);
    let mut most = 0.0_f64;
    for _ in 0..240 {
        let stop = Some(HeldStop { floor: 0.0 });
        let tau = DVec3::X * -1.0;
        jointed.held = vec![Held {
            link: 1,
            local: DVec3::ZERO,
            force: DVec3::ZERO,
            moment: DVec3::ZERO,
            tau,
            joint: Some(1),
            stop,
        }];
        assert!(jointed.integrate_free(&statics, g, h) && rigid.integrate_free(&statics, g, h));
        most = most.max(-jointed.held[0].tau.x);
    }
    let (a, b) = (&jointed.links[0], &rigid.links[0]);
    let (JointPos::Angle(qa), JointPos::Angle(qb)) = (a.q, b.q) else { panic!("no hinge") };
    assert!((qa - qb).abs() < 1e-9 && (a.qd.x - b.qd.x).abs() < 1e-9, "{qa} rad and {qb} rad");
    let JointPos::Travel(out) = jointed.links[1].q else { panic!("no slider") };
    assert!(out.abs() < 1e-12, "the bob slid {out} m");
    // `½ I ω² = m g c` from level to the bottom, `I` about the pivot.
    let about = ARM.1 + BOB.1 + ARM.0 * ARM.2.powi(2) + BOB.0 * BOB.2.powi(2);
    let bottom = BOB.0 * (G + 2.0 * mass * G * centre / about * BOB.2);
    assert!((most - bottom).abs() < 1e-3 * bottom, "{most} N at most against {bottom} N");
}
