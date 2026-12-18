//! PER-02 in the world: pushes at the pelvis of a person standing on level concrete.

use kn_math::DVec3;
use kn_person_body::Segment;

use super::{stand, standing_on};

/// What came of a push.
struct Pushed {
    /// Whether the person stands again within 3 s, over its ankles, still.
    recovered: bool,
    /// The farthest either foot moved, m.
    feet: f64,
    /// The farthest the centre of mass went ahead of the ankles, m.
    farthest: f64,
}

/// Pushes the standing person forward at the pelvis with `impulse` N·s in one step, then holds it standing for 3 s.
fn push(impulse: f64) -> Pushed {
    let (mut world, mut person) = standing_on(DVec3::Y);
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
