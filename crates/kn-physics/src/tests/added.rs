//! A body's added inertia (`world/added.rs`): the fluid's inertia slows its response to every force but is never
//! weighed by gravity. Each against a hand calculation from rest over one step, `Δv = M⁻¹ F h`.

use kn_math::{DMat3, DVec3};

use crate::{AddedInertia, BodyDamping, BodyDesc, BodyId, MassProperties, Material, Pose, Settings, Shape, World};

/// A 0.2 m steel cube at 5 m, its mass and its principal inertia.
fn cube(w: &mut World) -> (BodyId, f64, f64) {
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let mass = MassProperties::of(&shape, &Material::STEEL);
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * 5.0))).unwrap();
    (body, mass.mass.value(), mass.inertia[2].value())
}

/// A 62.8 kg cube with 40 kg of added mass along x and none along y, in no gravity, pushed by 100 N along each for a
/// step from rest: along x it gains `F h / (m + a)`, along y `F h / m` (Newman 1977, section 4.13). Under gravity
/// with 20 kg added along y and no push, it falls at `m g / (m + a)` (its weight is its own mass's). Both to 1e-8
/// (measured 2.4e-9: the general solver's free-root step, as a body with added inertia is not a packed one).
#[test]
fn added_mass_slows_a_body_along_its_axis_and_is_not_weighed() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (body, m, _) = cube(&mut w);
    let mass = DMat3::from_diagonal(DVec3::new(40.0, 0.0, 0.0));
    assert!(w.set_added_inertia(body, AddedInertia { mass, ..AddedInertia::NONE }));
    let at = w.pose(body).unwrap().position;
    w.apply_force(body, DVec3::new(100.0, 100.0, 0.0), at);
    w.step();
    let h = w.settings().step.value();
    let (v, _) = w.velocity(body).unwrap();
    let want = DVec3::new(100.0 * h / (m + 40.0), 100.0 * h / m, 0.0);
    assert!((v - want).length() < 1e-8 * want.length(), "{v} against {want}");

    let mut w = World::default();
    let (body, m, _) = cube(&mut w);
    let mass = DMat3::from_diagonal(DVec3::new(0.0, 20.0, 0.0));
    assert!(w.set_added_inertia(body, AddedInertia { mass, ..AddedInertia::NONE }));
    w.step();
    let g = w.settings().gravity.y;
    let (v, _) = w.velocity(body).unwrap();
    let want = g * h * m / (m + 20.0);
    assert!((v.y - want).abs() < 1e-8 * want.abs(), "{} against {want}", v.y);
}

/// Surge coupled to yaw on a 62.8 kg cube (`I` 0.419 kg·m²): added 4 kg along x, 4 kg·m² about z and
/// `A₁₂[x, z] = c = 2 kg·m` (positive semidefinite, as a fluid's kinetic energy is), pushed by 100 N along x from rest
/// in no gravity: `[[m + 4, c], [c, I + 4]] [a, α] = [F, 0]` gives `a = F (I + 4) / D` and `α = −c F / D`
/// (Fossen 2011, eq. 6.7), read as `a h` and `α h` after one step, to 1e-6 (the velocity terms enter at second
/// order in `h`). The coupling alone, not positive semidefinite, is refused and counted.
#[test]
fn a_coupled_added_inertia_turns_a_body_pushed_straight() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (body, m, i) = cube(&mut w);
    let c = 2.0;
    let mut coupling = DMat3::ZERO;
    coupling.z_axis.x = c;
    let refused = w.refused();
    assert!(!w.set_added_inertia(body, AddedInertia { coupling, ..AddedInertia::NONE }));
    assert_eq!(w.refused(), refused + 1);
    let (mass, inertia) = (DMat3::from_diagonal(DVec3::X * 4.0), DMat3::from_diagonal(DVec3::Z * 4.0));
    assert!(w.set_added_inertia(body, AddedInertia { mass, coupling, inertia }));
    let at = w.pose(body).unwrap().position;
    w.apply_force(body, DVec3::X * 100.0, at);
    w.step();
    let h = w.settings().step.value();
    let det = (m + 4.0) * (i + 4.0) - c * c;
    let (v, omega) = w.velocity(body).unwrap();
    let (a, alpha) = (100.0 * (i + 4.0) / det, -c * 100.0 / det);
    assert!((v.x - a * h).abs() < 1e-6 * a * h, "{} against {}", v.x, a * h);
    assert!((omega.z - alpha * h).abs() < 1e-6 * alpha.abs() * h, "{} against {}", omega.z, alpha * h);
}

/// None is none: a body given added inertia and damping takes [`AddedInertia::NONE`] and [`BodyDamping::NONE`] back
/// (they were refused, the check's scale being zero), and then falls under gravity as if it had never had either:
/// `g h` after one step, to 1e-12.
#[test]
fn none_takes_added_inertia_and_damping_off() {
    let mut w = World::default();
    let (body, _, _) = cube(&mut w);
    let mass = DMat3::from_diagonal(DVec3::new(0.0, 20.0, 0.0));
    assert!(w.set_added_inertia(body, AddedInertia { mass, ..AddedInertia::NONE }));
    assert!(w.set_body_damping(body, BodyDamping { linear: mass, ..BodyDamping::NONE }));
    assert!(w.set_added_inertia(body, AddedInertia::NONE));
    assert!(w.set_body_damping(body, BodyDamping::NONE));
    w.step();
    let want = w.settings().gravity.y * w.settings().step.value();
    let (v, _) = w.velocity(body).unwrap();
    assert!((v.y - want).abs() < 1e-12, "{} against {want}", v.y);
}
