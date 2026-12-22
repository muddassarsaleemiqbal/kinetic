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
            stop: Some(HeldStop { joint: link, floor }),
        })
        .collect();
    let mut t = Tree { links, held, ..Tree::default() };
    t.forward_kinematics(&[Pose::IDENTITY]);
    t
}

/// What the two stops hold once trimmed under `gravity` along y.
fn trimmed(pushes: [f64; 2], floors: [f64; 2], gravity: f64) -> [f64; 2] {
    let mut t = sliders(pushes, floors);
    t.trim_stops(&[Pose::IDENTITY], DVec3::Y * gravity, 1.0 / 240.0);
    [0, 1].map(|i| t.held[i].tau.x)
}

/// The steady load: each stop holds up the weight on it, `(m₁ + m₂) g` = 49.033 N and `m₂ g` = 19.613 N, and keeps it bit
/// for bit, as the tree keeps its last accelerations.
#[test]
fn a_steady_push_is_held_whole() {
    let steady = [(MASSES[0] + MASSES[1]) * G, MASSES[1] * G];
    let mut t = sliders(steady, [0.0; 2]);
    for (l, a) in t.links.iter_mut().zip([0.25, -0.5]) {
        l.dyn_.qdd = DVec3::X * a;
    }
    t.trim_stops(&[Pose::IDENTITY], DVec3::Y * -G, 1.0 / 240.0);
    assert!([0, 1].map(|i| t.held[i].tau.x) == steady);
    assert!([0, 1].map(|i| t.links[i].dyn_.qdd.x) == [0.25, -0.5]);
}

/// After an impact a thousand times the weight, each stop is let hold the weight on it and no more; one kept short of
/// its weight keeps what it had.
#[test]
fn an_impacts_push_is_cut_to_the_weight_on_the_stop() {
    let steady = [(MASSES[0] + MASSES[1]) * G, MASSES[1] * G];
    let [a, b] = trimmed([5e4, 2e4], [0.0; 2], -G);
    // To the share of what was kept that the turns stop at.
    assert!((a - steady[0]).abs() < 1e-5 * 5e4 && (b - steady[1]).abs() < 1e-5 * 2e4, "{a} N and {b} N");
    let [a, b] = trimmed([10.0 * steady[0], 0.5 * steady[1]], [0.0; 2], -G);
    // The lower stop short, its body falls, and the upper's leans with that much less.
    let leans = MASSES[0] * G + 0.5 * steady[1];
    assert!((a - leans).abs() < 1e-5 * steady[0] && b == 0.5 * steady[1], "{a} N and {b} N");
}

/// A joint that leaves its stop of itself is held by nothing, and by its floor where it has one: pushed on up by 30 N, the
/// upper leaves the lower behind, whose stop then pushes it along, `m₂ / (m₁ + m₂)` of it.
#[test]
fn a_joint_leaving_its_stop_is_let_go() {
    assert!(trimmed([100.0, 50.0], [0.0; 2], G) == [0.0, 0.0]);
    let [a, b] = trimmed([100.0, 50.0], [30.0, 0.0], G);
    assert!(
        (a - 30.0).abs() < 1e-12 && (b - 30.0 * MASSES[1] / (MASSES[0] + MASSES[1])).abs() < 1e-4,
        "{a} N and {b} N"
    );
}
