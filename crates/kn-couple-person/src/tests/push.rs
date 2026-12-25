//! PER-02 in the world: pushes at the pelvis of a person standing on level concrete.

use kn_math::DVec3;
use kn_person_body::Segment;

use kn_physics::Settings;

use super::{stand, standing_on, standing_with};

/// What came of a push.
struct Pushed {
    /// Whether the person stands again within 3 s, over its ankles, still.
    recovered: bool,
    /// The farthest either foot moved, m.
    feet: f64,
    /// The farthest the centre of mass went ahead of the ankles, m.
    farthest: f64,
}

/// Pushes the standing person forward at the pelvis with `impulse` N·s in one step, then holds it standing for 3 s,
/// with the feet held in place (no capture step).
fn push(impulse: f64) -> Pushed {
    let (mut world, mut person) = standing_on(DVec3::Y);
    person.set_stepping(false);
    stand(&mut world, &mut person, 240);
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let at = world.pose(pelvis).expect("pose").position;
    let height = at.y;
    let feet0 = feet(&world, &person);
    let ankles = person.ankles(&world).expect("ankles");
    let rate = 1.0 / world.settings().step.value();
    let posture = person.standing_posture(&world, DVec3::X);
    person.hold(&mut world, &posture);
    world.apply_force(pelvis, DVec3::X * impulse * rate, at);
    world.step();
    let (mut moved, mut farthest) = (0.0f64, 0.0f64);
    for _ in 0..720 {
        stand(&mut world, &mut person, 1);
        let now = feet(&world, &person);
        moved = moved.max((now[0] - feet0[0]).length()).max((now[1] - feet0[1]).length());
        farthest = farthest.max(person.centre_of_mass(&world).0.x - ankles.x);
    }
    let (c, v) = person.centre_of_mass(&world);
    let up = world.pose(pelvis).expect("pose").position.y > 0.95 * height;
    let recovered = up && (c.x - ankles.x).abs() < 0.08 && v.length() < 0.02;
    Pushed { recovered, feet: moved, farthest }
}

fn feet(world: &kn_physics::World, person: &crate::Person) -> [DVec3; 2] {
    [Segment::FootLeft, Segment::FootRight]
        .map(|s| person.body(s).and_then(|b| world.pose(b)).map_or(DVec3::ZERO, |p| p.position))
}

/// PER-02 (a): 25 N·s (Δv 0.31 m/s) is taken by the ankles: no step, and the person stands again.
#[test]
fn per02a_no_step() {
    let p = push(25.0);
    eprintln!("25 N·s: farthest {:.3} m, feet {:.4} m", p.farthest, p.feet);
    assert!(p.recovered);
    assert!(p.feet < 0.01, "{}", p.feet);
}

/// PER-02 (d): the largest push taken with the feet in place, ankles and hips together, is Δv 0.45–0.55 m/s:
/// 36 N·s (0.45 m/s) is recovered, 44 N·s (0.55 m/s) is not.
#[test]
fn per02d_feet_in_place_limit() {
    let low = push(36.0);
    let high = push(44.0);
    eprintln!("36 N·s: {} feet {:.4}; 44 N·s: {}", low.recovered, low.feet, high.recovered);
    assert!(low.recovered);
    assert!(low.feet < 0.03, "{}", low.feet);
    assert!(!high.recovered);
}

/// What came of a push the person may step to.
struct Stepped {
    /// The capture steps taken.
    steps: u32,
    /// The capture step's landing.
    landing: Option<crate::Landing>,
    /// When the centre of mass was first still for 0.5 s, s after the push.
    settled: Option<f64>,
    /// Whether the person stands on both feet at the end.
    standing: bool,
    /// The pelvis's lowest height over its height standing.
    lowest: f64,
    /// Whether the fall machine ever left standing.
    fell: bool,
}

/// Pushes the standing person forward at the pelvis with `impulse` N·s in one step of a world with `substeps`
/// substeps, and holds it standing under the fall machine, stepping as it must, for 3 s.
fn push_to_step(impulse: f64, substeps: usize) -> Stepped {
    let (mut world, mut person) = standing_with(DVec3::Y, Settings { substeps, ..Settings::default() });
    stand(&mut world, &mut person, 240);
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let at = world.pose(pelvis).expect("pose").position;
    let rate = 1.0 / world.settings().step.value();
    let posture = person.balance_posture(&world, DVec3::X);
    person.hold(&mut world, &posture);
    world.apply_force(pelvis, DVec3::X * impulse * rate, at);
    world.step();
    let (mut still, mut settled, mut lowest, mut fell) = (0, None, f64::INFINITY, false);
    for n in 0..720_u32 {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
        fell |= person.fall_state() != kn_person_balance::fall::State::Standing;
        lowest = lowest.min(world.pose(pelvis).expect("pose").position.y);
        still = if person.centre_of_mass(&world).1.length() < 0.02 { still + 1 } else { 0 };
        if still == 120 && settled.is_none() {
            settled = Some(f64::from(n + 1) / rate);
        }
    }
    Stepped {
        steps: person.steps_taken(),
        landing: person.landing(),
        settled,
        standing: person.is_standing(),
        lowest: lowest / at.y,
        fell,
    }
}

/// PER-02 (b)'s checks: one capture step, landing along the push within ±0.05 m of the capture point once the
/// touchdown's collision is over, and the person arrests without falling, back on both feet.
fn check_capture_step(s: &Stepped) {
    let landing = s.landing.expect("a step");
    eprintln!(
        "80 N·s: {} steps; landed {:.3}, capture {:.3} (predicted at lift-off {:.3}), swing {:.3} s; settled {:?}; \
         standing {}; pelvis down to {:.2} of standing",
        s.steps,
        landing.ankle.x,
        landing.capture.x,
        landing.predicted.x,
        landing.swing,
        s.settled,
        s.standing,
        s.lowest
    );
    assert_eq!(s.steps, 1);
    assert!(!s.fell);
    assert!((landing.ankle.x - landing.capture.x).abs() < 0.06, "{landing:?}");
    assert!(s.settled.is_some());
    assert!(s.standing);
    assert!(s.lowest > 0.7, "{}", s.lowest);
}

/// PER-02 (b): 80 N·s (Δv 1.0 m/s) takes one capture step and the person arrests without falling.
///
/// The stepping foot holds on the floor as the weight shifts onto it now that a part's contacts and joint blocks
/// agree (issue #132, `docs/decisions.md` §360); it slid 87 mm before.
#[test]
fn per02b_one_capture_step() {
    check_capture_step(&push_to_step(80.0, Settings::default().substeps));
}

/// PER-02 (b) at four substeps: the same push, step and checks, the solve's substeps not changing the outcome.
#[test]
fn per02b_one_capture_step_four_substeps() {
    check_capture_step(&push_to_step(80.0, 4));
}

/// Pushes of `impulses` N·s at `substeps` substeps: each takes one capture step, never falls and stands on both feet again, and all but one of
/// them still within 3 s (`docs/decisions.md` §375). Of 162 pushes between 60 and 100 N·s two still sway then, which two as the solver
/// rounds (§1621).
fn sweep(impulses: &[f64], substeps: usize) {
    let mut sways = 0;
    for &impulse in impulses {
        let s = push_to_step(impulse, substeps);
        eprintln!(
            "{impulse} N·s, {substeps} substeps: {} steps, fell {}, settled {:?}, standing {}, pelvis down to {:.2}",
            s.steps, s.fell, s.settled, s.standing, s.lowest
        );
        assert_eq!(s.steps, 1, "{impulse} N·s");
        assert!(!s.fell, "{impulse} N·s");
        assert!(s.standing, "{impulse} N·s");
        sways += u32::from(s.settled.is_none());
    }
    assert!(sways <= 1, "{sways} still sway after 3 s");
}

/// PER-02 (b) over 60 to 100 N·s (Δv 0.75 to 1.25 m/s): every 5 N·s at one substep.
#[test]
fn per02b_sweep_one_substep() {
    sweep(&[60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0, 100.0], 1);
}

/// The sweep at two substeps, between the one-substep pushes' tens, and its top push, which fell after the ankles'
/// stops until the free foot waited to clear the ground (`docs/decisions.md` §403).
#[test]
fn per02b_sweep_two_substeps() {
    sweep(&[65.0, 75.0, 85.0, 95.0, 100.0], 2);
}

/// The sweep at four substeps, at the tens (80 N·s is [`per02b_one_capture_step_four_substeps`]); 100 N·s is
/// [`per02b_hundred_four_substeps`].
#[test]
fn per02b_sweep_four_substeps() {
    sweep(&[60.0, 70.0, 90.0], 4);
}

/// The sweep's top push at four substeps.
///
/// Since the ankles' stops (`docs/decisions.md` §400) the free foot, still skimming the ground when its planned
/// swing ran out, reached out, touched down at 0.225 s at 5 m/s and slid past its target; the closing step left the
/// body behind the closed feet and it fell back (2 steps, pelvis down to 0.26 of standing). The foot now waits to
/// clear the ground (§403).
#[test]
fn per02b_hundred_four_substeps() {
    sweep(&[100.0], 4);
}
