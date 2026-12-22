//! A half-full tanker tips sooner than the same load made fast (`docs/decisions.md` §684).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, JointDesc, JointKind, MassProperties, Material, Payload, Pose, Settings, Shape, World};
use kn_storage::tank;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Seconds};

use crate::CarriedTank;

const CHASSIS: f64 = 6_000.0;
/// Half its track, its chassis' centre's height and its barrel's axis's, m.
const HALF: f64 = 1.0;
const LOW: f64 = 0.5;
const AXIS: f64 = 2.0;

/// A chassis tipped by `lean` onto its low wheels, which it can only turn about, let go with its half-full barrel on it,
/// its liquid free or frozen level: how fast it turns down after half a second, rad/s.
fn turns(lean: f64, frozen: bool) -> f64 {
    let mut world = World::new(Settings::default());
    let gravity = 9.806_65;
    let tilt = DQuat::from_rotation_x(lean);
    // The low wheels stand at `z = HALF`; the chassis' centre from them.
    let centre = DVec3::new(0.0, LOW, -HALF);
    let size = DVec3::new(8.0, 0.4, 2.0);
    let props = MassProperties {
        mass: Kilograms::new(CHASSIS),
        inertia: [2_100.0, 34_000.0, 32_100.0].map(KilogramMetersSquared::new),
        volume: Shape::cuboid(size).volume(),
    };
    let pose = Pose { position: tilt * centre, rotation: tilt };
    let chassis =
        world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, pose).with_mass(props)).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, -centre, DVec3::X);
    let block = BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::IDENTITY);
    let road = world.add_body(&block).unwrap();
    world.add_joint(road, chassis, &hinge).unwrap();
    world.set_group(road, 1);
    world.set_group(chassis, 1);
    let spec = tank::TankSpec {
        shape: tank::Shape::Lying,
        size: DVec3::new(8.0, 2.0, 2.0),
        density: 840.0,
        baffles: 0,
        walls: 0,
        pickup: DVec3::new(0.0, -0.98, 0.0),
    };
    let mut liquid = tank::Tank::new(spec, CubicMeters::new(0.5 * spec.capacity().value()));
    liquid.settle(gravity * (tilt.inverse() * DVec3::Y));
    let up = DVec3::Y * (AXIS - LOW);
    let mut carried = CarriedTank::new(liquid, chassis, up);
    if frozen {
        let (mass, _, inertia) = carried.tank.payload();
        let centre = up - DVec3::Y * (4.0 / (3.0 * core::f64::consts::PI));
        assert!(world.set_body_payload(chassis, Payload { mass, centre, inertia }, DVec3::ZERO));
    }
    let h = world.settings().step;
    for _ in 0..120 {
        assert!(frozen || carried.prepare(&mut world));
        world.step();
        if !frozen {
            carried.finish(&world, gravity, Seconds::new(h.value()));
        }
    }
    world.velocity(chassis).unwrap().1.x
}

/// Its liquid pushes through the barrel's axis whichever way it lies, so it tips past
/// `tan θ = ½ T (W_c + W_l) / (W_c h_c + W_l h_axis) = 34.5°`, where the same load made fast, its centre 0.42 m lower,
/// stands up to 40.1°.
#[test]
fn a_half_full_tanker_tips_sooner_than_a_solid_load() {
    let load = 840.0 * 0.5 * 8.0 * core::f64::consts::PI;
    let tips = |height: f64| libm::atan(HALF * (CHASSIS + load) / (CHASSIS * LOW + load * height));
    let (free, fast) = (tips(AXIS), tips(AXIS - 4.0 / (3.0 * core::f64::consts::PI)));
    let degree = 1.0_f64.to_radians();
    let rates = [turns(free - degree, false), turns(free + degree, false), turns(free + degree, true)];
    println!("tips at {:.1}° free, {:.1}° fast; turns {rates:.3?} rad/s", free.to_degrees(), fast.to_degrees());
    assert!(rates[0] < 0.0 && rates[1] > 0.0 && rates[2] < 0.0, "{rates:?}");
    assert!(turns(fast - degree, true) < 0.0 && turns(fast + degree, true) > 0.0);
}
