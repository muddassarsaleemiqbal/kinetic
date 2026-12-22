//! A disc quenched hot, in its caliper on a turning wheel.

use kn_math::DVec3;
use kn_net_core::{Domain, Network, Node, Settings};
use kn_net_fluid::{Cylinder, HYDRAULIC_OIL};
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::{Kelvin, Meters, Seconds, SquareMeters};
use kn_wear::Disc;

use super::{Source, close};
use crate::DiscBrake;

/// A 57 mm piston 5 mm out.
const BORE: f64 = 0.057;
const HOME: f64 = 0.005;

/// The torque of a braked wheel turning at 40 rad/s, its caliper filled with 0.15 mL and its line then shut: the mean over
/// a second, and its greatest less its least.
fn brake(disc: Disc) -> (f64, f64) {
    let mut world = World::new(kn_physics::Settings { gravity: DVec3::ZERO, ..kn_physics::Settings::default() });
    let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY);
    let post = world.add_body(&post).unwrap();
    // Heavy enough to turn on through a second of braking.
    let mut wheel = BodyDesc::dynamic(Shape::cuboid(DVec3::new(1.0, 2.0, 2.0)), Material::STEEL, Pose::at(DVec3::X));
    wheel.angular_velocity = DVec3::X * 40.0;
    let wheel = world.add_body(&wheel).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::X, DVec3::ZERO, DVec3::X);
    let hinge = world.add_joint(post, wheel, &hinge).unwrap();
    let mut net = Network::<f64>::new(Settings::default());
    let line = net.node(Domain::Hydraulic);
    let size = [BORE, 0.0, 0.03].map(Meters::new);
    let piston = net.add(Cylinder::new(line, Node::REFERENCE, size[0], size[1], size[2], HYDRAULIC_OIL));
    let pedal = net.add(Source::pushing(line));
    let brake = DiscBrake::new(disc, hinge, piston, (Meters::new(0.12), Meters::new(HOME)));
    let step = world.settings().step.value();
    let mut torques = Vec::new();
    for k in 0..360 {
        let push = if k > 0 && k <= 60 { 0.15e-6 / (60.0 * step) } else { 0.0 };
        net.get_mut(pedal).unwrap().push = push;
        brake.prepare(&mut net, &world);
        net.step(Seconds::new(step)).unwrap();
        let torque = brake.grip(&net, &mut world, 0.4).value();
        world.step();
        if k >= 120 {
            torques.push(torque);
        }
    }
    let count: f64 = torques.iter().map(|_| 1.0).sum();
    let [most, least] = [f64::max, f64::min].map(|f| torques.iter().copied().fold(torques[0], f));
    (torques.iter().sum::<f64>() / count, most - least)
}

/// A 22 mm disc at 480 °C stands a puddle, 235 MPa in its skin; at 650 °C it takes 340, past its iron's 250, cracks, and
/// stands 18 µm proud where it was wet. True, it brakes evenly. Warped, each turn it squeezes `A w` = 45 mm³ of oil out of
/// the 36.6 cm³ its caliper holds and back, 12.3 bar at 1 GPa (2 %), and its torque pulses by that on both its pads.
#[test]
fn a_disc_quenched_hot_cracks_and_judders() {
    let at = |c: f64| Kelvin::from_celsius(c).unwrap();
    let mut disc = Disc::new(Meters::new(0.022), Meters::new(0.02), SquareMeters::new(0.04));
    assert!(!disc.splash(at(480.0)) && disc.warp().value() == 0.0, "{} Pa", disc.shock(at(480.0)));
    let (even, pulse) = brake(disc);
    assert!(pulse < 1e-3 * even && even > 100.0, "{even} N·m, {pulse}");

    assert!(disc.splash(at(650.0)) && disc.is_cracked());
    let warp = disc.warp().value();
    let (_, pulse) = brake(disc);
    let area = core::f64::consts::PI * BORE * BORE / 4.0;
    let holds = 0.05 * area * 0.03 + 2e-5 + area * HOME;
    let squeeze = HYDRAULIC_OIL.bulk_modulus.value() * area * warp / holds;
    let hand = 2.0 * 0.4 * 0.12 * area * squeeze;
    assert!(close(pulse, hand, 0.02), "{pulse} N·m against {hand}");
    disc.skim();
    assert!(disc.warp().value() == 0.0 && close(disc.thickness().value(), 0.022 - warp, 1e-12));
}
