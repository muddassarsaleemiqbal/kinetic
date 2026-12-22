//! Where the road's load comes into a wheel (`super::super::seat`), and what a wheel's loads sum to with it (#107).

use kn_math::DVec3;
use kn_physics::BodyLoad;
use kn_units::Radians;

use super::car::{WHEEL, sedan};
use crate::Plane;

/// The loads' sum: the force, and the moment about `about`.
fn sum(loads: &[BodyLoad], about: DVec3) -> (DVec3, DVec3) {
    loads
        .iter()
        .fold((DVec3::ZERO, DVec3::ZERO), |(f, m), l| (f + l.force, m + l.moment + (l.at - about).cross(l.force)))
}

/// A sedan standing on a 10° slope on its brakes: a wheel's loads, its hub's and its road's, sum to its weight's
/// opposite, to 0.2 % of the 3.4 kN the road puts on it (a hub on a sprung slider reads its load that far short,
/// `kn-physics` `tests::external_sprung`) and with no moment left. What seating adds sums to nothing to rounding. Seated, the road's whole force comes in at the rim's radius, none of it
/// outside 40° of the patch's line, and nothing but the hub's load is left at the centre.
#[test]
fn a_wheels_loads_come_in_over_its_rims_arc_and_still_sum_to_its_weight() {
    let slope = Radians::new(10_f64.to_radians());
    let road = Plane::slope(slope);
    let mut car = sedan(slope);
    for t in &mut car.tyres {
        t.set_brake(kn_units::NewtonMeters::new(2000.0));
    }
    for _ in 0..1200 {
        car.world.wake(car.body);
        car.step(&road);
    }
    let weight = car.world.settings().gravity * WHEEL;
    for t in &car.tyres {
        let centre = car.world.pose(t.wheel).unwrap().position;
        let mut loads = Vec::new();
        car.world.body_loads(t.wheel, &mut loads);
        let (f, m) = sum(&loads, centre);
        assert!((f + weight).length() < 2e-3 * t.load().value() && m.length() < 1e-6, "{f} N and {m} N·m on {weight}");
        let hub = loads[0];
        let read = loads.len();
        t.seat(&car.world, &mut loads);
        let (added, turned) = sum(&loads[read..], centre);
        assert!(added.length() < 1e-9 && turned.length() < 1e-9, "added {added}, {turned}");
        // At the centre: the hub's load, the rows' and the seat's taking of them, which leave the hub's.
        let at_centre: DVec3 = loads.iter().filter(|l| (l.at - centre).length() < 1e-6).map(|l| l.force).sum();
        assert!((at_centre - hub.force).length() < 1e-9 * hub.force.length(), "{at_centre} for {}", hub.force);
        let rim = 0.5 * t.size.rim.value();
        let on_rim: Vec<_> = loads.iter().filter(|l| (l.at - centre).length() > 1e-6).collect();
        let down = -road.road.normal;
        for l in &on_rim {
            let arm = l.at - centre;
            assert!((arm.length() - rim).abs() < 1e-9 && arm.dot(down) > rim * 0.76, "{arm}");
        }
        let force: DVec3 = on_rim.iter().map(|l| l.force).sum();
        assert!((force.dot(-down) - t.load().value()).abs() < 1e-6 * t.load().value(), "{force}");
    }
}
