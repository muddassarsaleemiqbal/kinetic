//! A friction row whose cap follows its normal row's push within the solve (#112).

use kn_math::DVec3;
use kn_units::{KilogramMetersSquared, Kilograms, Newtons};

use crate::{BodyDesc, ExternalKind, MassProperties, Material, Pose, RowSide, Settings, Shape, World};

const G: f64 = 9.806_65;
const MASS: f64 = 100.0;

/// A 100 kg block on a slope of `tan θ = slope`, as gravity tilted, held by a one-sided row along the slope's normal
/// and a friction row along it tied to that row's push by Coulomb's law `cohesion + μ N`. Its speed down the slope
/// after the first step and after one second.
fn slide(slope: f64, mu: f64, cohesion: f64) -> (f64, f64) {
    let theta = slope.atan();
    let gravity = DVec3::new(G * theta.sin(), -G * theta.cos(), 0.0);
    let mut w = World::new(Settings { gravity, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.5));
    let props = MassProperties {
        mass: Kilograms::new(MASS),
        inertia: [KilogramMetersSquared::new(4.0); 3],
        volume: shape.volume(),
    };
    let block = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::ZERO)).with_mass(props)).unwrap();
    let side = |dir: DVec3| [RowSide::Body { body: block, force: dir, point: DVec3::ZERO, moment: DVec3::ZERO }];
    let normal = w.add_external_row(&side(DVec3::Y), ExternalKind::Unilateral { gap: 0.0 }).unwrap();
    let grip = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
    let friction = w.add_external_row(&side(DVec3::X), grip).unwrap();
    assert!(w.tie_friction(friction, normal, mu, Newtons::new(cohesion)));
    w.step();
    let first = w.velocity(block).unwrap().0.x;
    for _ in 1..240 {
        w.step();
    }
    (first, w.velocity(block).unwrap().0.x)
}

/// Just below its limit (`tan θ` 0.45 against `μ` 0.5) the block holds from the first step: its grip is `μ N` with
/// the `N` of that step, where a cap from the step before had none on the first step and let it slip. Just above
/// (`tan θ` 0.55), it slides at `g (sin θ − μ cos θ)` = 0.4385 m/s² (Coulomb), 0.4385 m/s after a second. With
/// cohesion it holds more: at `tan θ` 0.45 and `μ` 0.3, 20 % of the normal force as cohesion holds it, and 10 % lets
/// it slide at `g sin θ − (C/m + μ g cos θ)`. Tolerances 1e-9 m/s held and 0.5 % sliding.
#[test]
fn a_tied_grip_follows_its_load_within_the_step() {
    let n = |slope: f64| MASS * G * slope.atan().cos();
    let (first, held) = slide(0.45, 0.5, 0.0);
    assert!(first.abs() < 1e-9 && held.abs() < 1e-9, "held {first} {held}");
    let (_, moving) = slide(0.55, 0.5, 0.0);
    let t = 0.55_f64.atan();
    let want = G * (t.sin() - 0.5 * t.cos());
    assert!((moving - want).abs() <= 5e-3 * want, "slides at {moving} against {want}");
    let (first, held) = slide(0.45, 0.3, 0.2 * n(0.45));
    assert!(first.abs() < 1e-9 && held.abs() < 1e-9, "with cohesion held {first} {held}");
    let (_, moving) = slide(0.45, 0.3, 0.1 * n(0.45));
    let t = 0.45_f64.atan();
    let want = G * t.sin() - (0.1 * n(0.45) / MASS + 0.3 * G * t.cos());
    assert!((moving - want).abs() <= 5e-3 * want, "with cohesion slides at {moving} against {want}");
}
