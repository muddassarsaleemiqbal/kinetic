//! The branch-by-branch step must leave a tree exactly as the serial step does: every field, bit for bit, on the
//! success path and after a failed step (`{:?}` prints each `f64` so that it reads back to the same bits, and tells
//! `-0.0` from `0.0`).

use core::cell::Cell;

use kn_body::{Pose, Sv};
use kn_math::{DMat3, DQuat, DVec3};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter};

use crate::joint::Compliance;
use crate::rk4::Smooth;
use crate::{Held, JointDesc, JointKind, JointPos, Link, LinkDynamics, Parent, Stage, Tree};

const H: f64 = 1.0 / 240.0;
const G: DVec3 = DVec3::new(0.0, -9.81, 0.0);
const BRANCHES: usize = 48;
const DEPTH: usize = 12;

thread_local! {
    /// Branch steps that ran to the end on this thread.
    pub(super) static TAKEN: Cell<usize> = const { Cell::new(0) };
}

fn f(i: usize) -> f64 {
    f64::from(u32::try_from(i).unwrap_or(0))
}

/// Link `depth` of branch `b`: its joint, by turns a hinge, a slider, a ball, a sprung hinge and a weld. A sprung
/// joint's damping includes the `h k` that backward Euler on its spring used to add (#71): the tree then moves as it
/// did when the test was written, its joints within `MAX_TURN` a step, so that every step is taken branch by branch.
fn joint(b: usize, depth: usize, index: usize) -> (JointDesc, JointPos) {
    let axis = [DVec3::Z, DVec3::X, DVec3::new(1.0, 1.0, 0.0), DVec3::Y][(b + depth) % 4];
    let (kind, q) = match (b + 2 * depth) % 5 {
        0 | 3 => (JointKind::Hinge { limits: None }, JointPos::Angle(0.05 * f(depth) - 0.1)),
        1 => (JointKind::Slider { limits: None }, JointPos::Travel(0.01 * f(b % 3))),
        2 => (JointKind::Ball, JointPos::Rot(DQuat::from_rotation_z(0.02 * f(depth)))),
        _ => (JointKind::Fixed, JointPos::None),
    };
    let reach = 0.3 + 0.01 * f(index % 7);
    let mut desc = JointDesc::new(kind, DVec3::new(reach, -0.05, 0.02), DVec3::new(-reach, 0.0, 0.0), axis);
    if (b + depth).is_multiple_of(3) {
        desc.compliance = Compliance {
            angular_stiffness: NewtonMetersPerRadian::new(400.0),
            angular_damping: NewtonMeterSecondsPerRadian::new(3.0 + 400.0 * H),
            linear_stiffness: NewtonsPerMeter::new(2_000.0),
            linear_damping: NewtonSecondsPerMeter::new(20.0 + 2_000.0 * H),
        };
    }
    (desc, q)
}

/// A free root carrying 48 branches of 12 links (577 links). The first half are numbered depth first; the second
/// half breadth first after them, so their descendants come after later root children's, as a crane's do.
fn crane() -> Tree {
    let link = |body: usize, parent: Parent, joint: Option<(usize, JointDesc)>, q: JointPos| Link {
        body,
        parent,
        joint,
        q,
        qd: DVec3::new(0.3, -0.2, 0.1) * (0.5 - f(body % 5) * 0.25),
        pose: Pose::new(DVec3::new(0.0, 2.0, 0.0), DQuat::from_rotation_y(0.3)),
        mass: 2.0 + f(body % 4),
        inertia: DVec3::new(0.1, 0.2, 0.3) * (1.0 + f(body % 3)),
        added: kn_body::Si::ZERO,
        // One link in five stands in water: its damping reads its velocity at each step's own start.
        damping: if body.is_multiple_of(5) {
            kn_body::Si::rigid(6.0, DVec3::new(0.02, 0.0, -0.01), DMat3::from_diagonal(DVec3::new(0.5, 0.8, 0.3)))
        } else {
            kn_body::Si::ZERO
        },
        force: DVec3::new(0.0, 0.0, 1.5) * f(body % 2),
        torque: DVec3::ZERO,
        v: Sv::ZERO,
        dyn_: LinkDynamics { drive: 0.4 * f(body % 3), drive_damping: 0.1 * f(body % 2), ..LinkDynamics::default() },
        rk: Stage::default(),
        riders: Vec::new(),
        slide: None,
    };
    let mut links = vec![link(0, Parent::Free, None, JointPos::None)];
    let mut index = vec![[0_usize; DEPTH]; BRANCHES];
    let mut add = |links: &mut Vec<Link>, b: usize, depth: usize| {
        let parent = if depth == 0 { 0 } else { index[b][depth - 1] };
        let at = links.len();
        let (desc, q) = joint(b, depth, at);
        links.push(link(at, Parent::Link(parent), Some((at, desc)), q));
        index[b][depth] = at;
    };
    for b in 0..BRANCHES / 2 {
        for depth in 0..DEPTH {
            add(&mut links, b, depth);
        }
    }
    for depth in 0..DEPTH {
        for b in BRANCHES / 2..BRANCHES {
            add(&mut links, b, depth);
        }
    }
    let held = [0, 5, 5, 130, 400, 576]
        .into_iter()
        .map(|link| Held {
            row: None,
            link,
            local: DVec3::new(0.1, 0.0, -0.05),
            force: DVec3::new(3.0, 1.0, -2.0),
            moment: DVec3::new(0.0, 0.2, 0.0),
            tau: DVec3::new(0.3, 0.0, 0.0),
            joint: None,
            stop: false,
        })
        .collect();
    let mut t =
        Tree { links, held, root_w: DVec3::new(0.1, 0.2, -0.3), root_v: DVec3::new(1.0, 0.0, 0.5), ..Tree::default() };
    t.forward_kinematics(&[]);
    t
}

fn taken() -> usize {
    TAKEN.with(Cell::get)
}

fn assert_same(branched: &Tree, serial: &Tree) {
    assert_eq!(format!("{branched:?}"), format!("{serial:?}"));
}

#[test]
fn a_branch_step_is_the_serial_step_bit_for_bit() {
    let mut branched = crane();
    let mut serial = branched.clone();
    for step in 0..24 {
        let before = taken();
        assert!(branched.integrate_free_with(&[], G, H, (true, Smooth::Free)));
        assert_eq!(taken(), before + 1, "step {step} ran serially");
        assert!(serial.integrate_free_with(&[], G, H, (false, Smooth::Free)));
        assert_same(&branched, &serial);
        // The constraint solver's move, with no impulses: the joints and root stay where the free motion left them.
        branched.integrate_positions(&[], H);
        serial.integrate_positions(&[], H);
    }
}

#[test]
fn a_branch_step_runs_the_same_on_one_thread() {
    let Ok(pool) = rayon::ThreadPoolBuilder::new().num_threads(1).build() else { return };
    let mut one = crane();
    let mut many = one.clone();
    for _ in 0..6 {
        assert!(pool.install(|| one.integrate_free_with(&[], G, H, (true, Smooth::Free))));
        assert!(many.integrate_free_with(&[], G, H, (true, Smooth::Free)));
        assert_same(&one, &many);
        one.integrate_positions(&[], H);
        many.integrate_positions(&[], H);
    }
}

#[test]
fn a_step_whose_rates_end_infinite_fails_as_the_serial_step_does() {
    let mut branched = crane();
    branched.links[400].force = DVec3::new(f64::INFINITY, 0.0, 0.0);
    let mut serial = branched.clone();
    let before = taken();
    assert!(!branched.integrate_free_with(&[], G, H, (true, Smooth::Free)));
    assert!(!serial.integrate_free_with(&[], G, H, (false, Smooth::Free)));
    assert_eq!(taken(), before);
    assert_same(&branched, &serial);
}

#[test]
fn a_step_with_a_singular_root_inertia_fails_as_the_serial_step_does() {
    let mut branched = crane();
    branched.links[300].mass = f64::NAN;
    let mut serial = branched.clone();
    let before = taken();
    assert!(!branched.integrate_free_with(&[], G, H, (true, Smooth::Free)));
    assert!(!serial.integrate_free_with(&[], G, H, (false, Smooth::Free)));
    assert_eq!(taken(), before);
    assert_same(&branched, &serial);
}
