//! IMP-06: a front rail folds through the radiator core and the starter cable.

use kn_impact::{RateLaw, Tube};
use kn_math::DVec3;
use kn_net_core::{Domain, Network, Node, Settings as NetSettings};
use kn_net_dc::{Battery, Fuse, Resistor};
use kn_net_fluid::{COOLANT, Tank};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Amps, Coulombs, CubicMeters, KilogramsPerCubicMeter, Meters, Ohms, Pascals, Seconds, SquareMeters};

use super::Intrusion;
use crate::zone::{Barrier, Stage, Zone};

/// A square tube of side `side` and wall `wall`, mm, `length` m long, in mild steel of flow stress 297.5 MPa.
fn stage(side: f64, wall: f64, length: f64) -> Stage {
    let tube = Tube::Box { a: Meters::new(side / 1e3), b: Meters::new(side / 1e3), wall: Meters::new(wall / 1e3) };
    Stage { tube, length: Meters::new(length), flow: Pascals::new(297.5e6) }
}

/// IMP-06: a 1500 kg body at 10 m/s on one zone on its centre line (a 0.4 m crash box, then a 0.7 m rail) into a
/// barrier, with the radiator core 50 mm behind the tip and the starter cable 100 mm. Its 12 V battery (0.01 Ω)
/// feeds the cable (0.01 Ω) through a 30 A fuse; its radiator holds 8 L of coolant over 0.05 m². The chain, exactly
/// in this order and with no chance in it: the zone folds past 50 mm and the core is holed (50 mm²), then past
/// 100 mm and the cable is pinched to earth; the fault current, about 600 A, blows the fuse by its own law; the hole
/// drains the coolant and its head falls, by the square-root law: `Cd A √(2 p / ρ)` at the core's pressure (the hole
/// is about 8 mm across, its Reynolds number about 14,000, issue #142; about 46 mL/s here, the tank's stiff outlet
/// fitting taking 0.5 kPa of the 1.6 kPa head). Tolerance 1 % (the orifice's laminar smoothing is 1e-5 here).
#[test]
fn imp_06_a_rail_folding_through_the_front_blows_the_fuse_and_drains_the_radiator() {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let size = DVec3::new(4.5, 1.8, 1.4);
    let material =
        Material { density: KilogramsPerCubicMeter::new(1500.0 / (size.x * size.y * size.z)), ..Material::STEEL };
    let mut desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(DVec3::ZERO));
    desc.velocity = DVec3::X * 10.0;
    let car = world.add_body(&desc).expect("the car");
    let barrier = Barrier { point: DVec3::X * 2.30, normal: -DVec3::X };
    let stages = vec![stage(80.0, 2.0, 0.4), stage(100.0, 3.0, 0.7)];
    let mut zone = Zone::new(car, DVec3::X * 2.25, stages, RateLaw::MILD_STEEL);

    let mut dc = Network::<f64>::default();
    let (pos, cable) = (dc.node(Domain::Electric), dc.node(Domain::Electric));
    dc.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let fed = dc.node(Domain::Electric);
    let fuse = dc.add(Fuse::blade(pos, fed, Amps::new(30.0)));
    dc.add(Resistor::new(fed, cable, Ohms::new(0.01)));
    let mut pinch = Intrusion::pinch(&mut dc, cable, 0.100);

    let mut wet = Network::<f64>::new(NetSettings::default());
    let core = wet.node(Domain::Coolant);
    let tank =
        wet.add(Tank::new(core, SquareMeters::new(0.05), CubicMeters::new(0.010), CubicMeters::new(0.008), COOLANT));
    let mut hole = Intrusion::puncture(&mut wet, core, COOLANT, SquareMeters::new(50e-6), 0.050);

    let h = world.settings().step.value();
    let dt = Seconds::new(h);
    let (mut holed, mut pinched, mut blown) = (None, None, None);
    let mut head = 0.0;
    let mut start_flow = None;
    let mut start_pressure = 0.0;
    for k in 0..2400_u32 {
        let t = f64::from(k) * h;
        if t < 0.5 {
            zone.prepare(&mut world, &barrier).expect("the zone's row");
            world.step();
            zone.account(&world, &barrier);
        }
        if hole.check(&zone, &mut wet) {
            holed = Some(t);
            assert!(zone.crushed >= 0.050 && pinched.is_none());
        }
        if pinch.check(&zone, &mut dc) {
            pinched = Some(t);
            assert!(zone.crushed >= 0.100 && holed.is_some());
        }
        dc.step(dt).expect("the electrics");
        wet.step(dt).expect("the coolant");
        if k == 0 {
            head = wet.potential(core);
        }
        let gone = dc.get(fuse).is_some_and(Fuse::blown);
        if gone && blown.is_none() {
            blown = Some(t);
            assert!(pinched.is_some(), "the fuse blew before the pinch");
        }
        if holed.is_some() && start_flow.is_none() {
            start_flow = Some(hole.leak(&wet).value());
            start_pressure = wet.potential(core);
        }
    }
    assert!(holed.is_some() && pinched.is_some() && blown.is_some(), "{holed:?} {pinched:?} {blown:?}");
    let flow = start_flow.unwrap_or(0.0);
    let law = 0.61 * 50e-6 * (2.0 * start_pressure / 1040.0).sqrt();
    assert!((flow - law).abs() <= 0.01 * law, "the hole leaks {flow} m³/s against {law} at {start_pressure} Pa");
    let left = wet.get(tank).map_or(0.0, |tank| tank.contents().value());
    assert!(left < 0.008 - flow * 5.0, "{left} m³ left of 8 L after 10 s");
    assert!(wet.potential(core) < head, "the head did not fall");
}
