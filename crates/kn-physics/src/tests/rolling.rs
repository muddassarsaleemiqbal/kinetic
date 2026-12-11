//! A round body rolling on the ground stays on it (the round 8 review's risk 1).

use kn_math::DVec3;
use kn_units::Meters;

use super::ground;
use crate::{BodyDesc, Material, Pose, Shape, World};

/// A solid steel sphere of radius `r`, or a disc of radius `r` and 0.2 m thick standing on its rim (`wheel`), rolling
/// without slipping at `speed` along x on level concrete, stepped `steps` at 60 Hz with four substeps: its centre's
/// lowest and highest height, its mean vertical speed over the run, and how much its kinetic plus potential energy
/// rose from its mean over steps 20 to 29 to its mean over the last ten, as a fraction of the first.
fn roll(r: f64, speed: f64, steps: u32, wheel: bool) -> (f64, f64, f64, f64) {
    let mut w = World::default();
    ground(&mut w);
    let pi = core::f64::consts::PI;
    let (shape, turn, mass, inertia) = if wheel {
        // The disc's axis (its local x) along world z.
        let m = Material::STEEL.density.value() * pi * r * r * 0.2;
        let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(r) };
        (shape, kn_math::DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2), m, 0.5 * m * r * r)
    } else {
        let m = Material::STEEL.density.value() * 4.0 / 3.0 * pi * r * r * r;
        (Shape::Sphere { radius: Meters::new(r) }, kn_math::DQuat::IDENTITY, m, 0.4 * m * r * r)
    };
    // The wheel starts 0.05 mm into the ground: a cylinder placed exactly touching finds no contact in its first step
    // and falls `½ g h²`, 1.35 mm, a narrow-phase edge case of its own (filed; a box or sphere does not).
    let start = if wheel { r - 5e-5 } else { r };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::new(0.0, start, 0.0), turn));
    desc.velocity = DVec3::new(speed, 0.0, 0.0);
    // Rolling about z: ω × (−r ŷ) = v x̂ needs ω = −v/r ẑ.
    desc.angular_velocity = DVec3::new(0.0, 0.0, -speed / r);
    let ball = w.add_body(&desc).unwrap();
    let energy = |w: &World| {
        let (p, (v, om)) = (w.pose(ball).unwrap().position, w.velocity(ball).unwrap());
        0.5 * mass * v.length_squared() + 0.5 * inertia * om.length_squared() + mass * 9.806_65 * p.y
    };
    let (mut low, mut high, mut energies) = (f64::INFINITY, f64::NEG_INFINITY, Vec::new());
    let start = w.pose(ball).unwrap().position.y;
    for _ in 0..steps {
        w.step();
        let y = w.pose(ball).unwrap().position.y;
        (low, high) = (low.min(y), high.max(y));
        energies.push(energy(&w));
    }
    // From the first third of a second on, when a start a hair into the ground has been pushed out; means, since a
    // wheel on its two contact points rocks by micrometres from step to step.
    let mean = |e: &[f64]| e.iter().sum::<f64>() / 10.0;
    let (early, late) = (mean(&energies[20..30]), mean(&energies[energies.len() - 10..]));
    let mean_vy = (w.pose(ball).unwrap().position.y - start) / (f64::from(steps) / 60.0);
    (low, high, mean_vy, (late - early) / early)
}

/// A 0.25 m steel sphere, and a 0.35 m steel wheel on its rim, rolling at 3 m/s and 10 m/s (12 to 40 rad/s) on level
/// ground stay on it: each centre within 0.2 mm of its radius below and above, its mean vertical speed under 1 cm/s,
/// and its energy gaining no more than 1e-5 of itself over the run (a rolling body loses energy only to rolling
/// friction, which is none here). The review
/// worked out by hand that above `ω² > 2g/R` (8.9 rad/s here) a contact point found at the step's start rises
/// `R (1 − cos φ)` as the sphere turns `φ`, so the rows read the contact as opening, and the sphere would fall freely
/// for the rest of the step and be lifted back at the next.
#[test]
fn a_rolling_sphere_stays_on_the_ground() {
    for (r, wheel) in [(0.25, false), (0.35, true)] {
        for speed in [3.0, 10.0] {
            let (low, high, mean_vy, rise) = roll(r, speed, 60, wheel);
            let what = if wheel { "wheel" } else { "sphere" };
            assert!(low > r - 2e-4 && high < r + 2e-4, "the {what} at {speed} m/s went from {low} to {high} m");
            assert!(mean_vy.abs() < 0.01, "the {what} at {speed} m/s sank at {mean_vy} m/s");
            assert!(rise < 1e-5, "the {what}'s energy at {speed} m/s rose by {rise} of itself");
        }
    }
}
