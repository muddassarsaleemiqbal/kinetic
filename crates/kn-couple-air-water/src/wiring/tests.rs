use kn_math::DVec3;
use kn_net_core::{Domain, Network, Node};
use kn_net_dc::{Battery, Resistor};
use kn_net_protection::{Enclosure, Live, Proof, RIVER, SEA, Wet};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Coulombs, Meters, Ohms, Radians, Seconds, SquareMeters};

use super::Wiring;

/// A machine whose battery stands in an open tray 0.2 m over its middle, a 12 V, 60 Ah one of 10 mΩ, posts of 20 cm². In the
/// sea to 0.5 m over its middle they pass `σ √(4π A)` = 0.793 S: 12.72 V across 1.262 Ω and the battery's own is 10.0 A, a sixth
/// of its charge in an hour; a river takes a hundredth of that, and a connector sealed to 1 m nothing. Out of the water the
/// tray drains and the leak ends.
#[test]
fn the_sea_drains_a_wading_machines_battery() {
    for (water, amps) in [(SEA, 10.0), (RIVER, 0.1008)] {
        let mut world = World::new(Settings::default());
        let hull = BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(DVec3::ZERO));
        let body = world.add_body(&hull).unwrap();
        let mut net = Network::<f64>::default();
        let post = net.node(Domain::Electric);
        let charge = Coulombs::new(60.0 * 3600.0);
        let battery = net.add(Battery::lead_acid(post, Node::REFERENCE, 6, Ohms::new(0.01), charge));
        let live = Live { height: Meters::new(0.2), area: SquareMeters::new(2e-3), paths: 0.0 };
        let size = (SquareMeters::new(0.04), Meters::new(0.25));
        let mut on = |proof: Proof| {
            let enclosure = Enclosure::new(proof, size, SquareMeters::new(1e-3), Radians::new(0.0), live);
            let leak = net.add(Resistor::new(post, Node::REFERENCE, Ohms::new(1e12)));
            Wiring { body, at: DVec3::new(0.3, 0.2, 0.0), enclosure, leak }
        };
        let (mut tray, mut sealed) = (on(Proof::None), on(Proof::numeral(7)));
        let dt = Seconds::new(1.0);
        for second in 0..3600 {
            let around = |_: DVec3| (Meters::new(0.5), water);
            let _ = tray.wade(&world, around, &Wet::default(), dt, &mut net).unwrap();
            assert!(sealed.wade(&world, around, &Wet::default(), dt, &mut net).unwrap().value() <= 0.0);
            net.step(dt).unwrap();
            if second == 60 {
                let drawn = net.get(battery).unwrap().current().value();
                assert!((drawn / amps - 1.0).abs() < 0.005, "{drawn} A of {amps}");
            }
        }
        let left = net.get(battery).unwrap().state_of_charge();
        assert!((left - (1.0 - amps / 60.0)).abs() < 0.002, "{left}");
        for _ in 0..60 {
            let _ = tray.wade(&world, |_| (Meters::new(-1.0), water), &Wet::default(), dt, &mut net);
        }
        net.step(dt).unwrap();
        assert!(net.get(battery).unwrap().current().value() < 1e-9);
    }
}
