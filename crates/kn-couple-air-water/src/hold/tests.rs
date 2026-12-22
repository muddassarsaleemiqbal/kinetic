//! A tank's water carried and thrown back by the tank's own acceleration.

use kn_flood::{Compartment, Flooding};
use kn_hydro::HydroMesh;
use kn_math::DVec3;
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, Seconds};

use super::Hold;

const G: f64 = 9.806_65;

/// A tank 4 m long and 2 m wide with 0.5 m of water in it, 4,100 kg, held up and pushed ahead at 0.5 m/s²: the surface
/// tilts back by `a / g`, and the water's middle moves aft by the first mode's `(8 / π⁴) L² / h · a / g` = 0.134 m, of
/// the level surface's `L² / 12 h · a / g`. Hull and water weigh together.
#[test]
fn a_tanks_water_goes_aft_as_it_gathers_way() {
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let size = DVec3::new(4.0, 1.0, 2.0);
    // So stiff in turning that it stays level.
    let steady = MassProperties {
        mass: Kilograms::new(1_000.0),
        inertia: [KilogramMetersSquared::new(1e12); 3],
        volume: CubicMeters::new(8.0),
    };
    let desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(DVec3::Y * 10.0)).with_mass(steady);
    let tank = world.add_body(&desc).unwrap();
    let room = Compartment::new(HydroMesh::block(-0.5 * size, 0.5 * size), CubicMeters::new(4.0));
    let mut hold = Hold::new(Flooding::new(vec![room], Vec::new()));
    let sea = (KilogramsPerCubicMeter::new(1025.0), Meters::new(0.0));
    let push = DVec3::new(0.5, G, 0.0) * 5_100.0;
    for _ in 0..240 * 30 {
        assert!(hold.load(&mut world, tank, sea, Seconds::new(1.0 / 240.0)));
        let at = world.pose(tank).unwrap().position;
        world.apply_force(tank, push, at);
        world.step();
    }
    let carried = world.body_payload(tank).unwrap();
    let by_hand = -8.0 / core::f64::consts::PI.powi(4) * 16.0 / 0.5 * 0.5 / G;
    assert!((carried.mass.value() - 4_100.0).abs() < 1e-6);
    assert!(
        (carried.centre - DVec3::new(by_hand, -0.25, 0.0)).length() < 0.002,
        "{:?} against {by_hand}",
        carried.centre
    );
    let speed = world.velocity(tank).unwrap().0;
    assert!((speed - DVec3::X * 15.0).length() < 0.1, "{speed}");
}
