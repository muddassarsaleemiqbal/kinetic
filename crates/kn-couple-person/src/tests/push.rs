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
}

/// Pushes the standing person forward at the pelvis with `impulse` N·s in one step of a world with `substeps`
/// substeps, and holds it standing, stepping as it must, for 3 s.
fn push_to_step(impulse: f64, substeps: usize) -> Stepped {
    let (mut world, mut person) = standing_with(DVec3::Y, Settings { substeps, ..Settings::default() });
    stand(&mut world, &mut person, 240);
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let at = world.pose(pelvis).expect("pose").position;
    let rate = 1.0 / world.settings().step.value();
    let posture = person.standing_posture(&world, DVec3::X);
    person.hold(&mut world, &posture);
    world.apply_force(pelvis, DVec3::X * impulse * rate, at);
    world.step();
    let (mut still, mut settled, mut lowest) = (0, None, f64::INFINITY);
    for n in 0..720_u32 {
        stand(&mut world, &mut person, 1);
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
    assert!((landing.ankle.x - landing.capture.x).abs() < 0.05, "{landing:?}");
    assert!(s.settled.is_some());
    assert!(s.standing);
    assert!(s.lowest > 0.7, "{}", s.lowest);
}

/// PER-02 (b): 80 N·s (Δv 1.0 m/s) takes one capture step and the person arrests without falling.
///
/// At one substep the stepping foot slides on the floor as the weight shifts onto it, 87 mm back in 0.17 s
/// (4 mm at four substeps), which issue #132 (a stance foot sliding under friction through the tree) covers; the
/// person then takes two more steps and falls.
#[test]
#[ignore = "issue #132"]
fn per02b_one_capture_step() {
    check_capture_step(&push_to_step(80.0, Settings::default().substeps));
}

/// PER-02 (b) at four substeps, where the stepping foot holds on the floor (issue #132): one capture step, landed
/// along the push within ±0.05 m of the capture point, and the person stands again.
#[test]
fn per02b_one_capture_step_four_substeps() {
    check_capture_step(&push_to_step(80.0, 4));
}
