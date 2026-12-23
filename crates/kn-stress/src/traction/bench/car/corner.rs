//! One corner: its carrier on its spring, damper and stops, its knuckle and its wheel.

use kn_couple_traction::{Hitch, Parts, Shock, Sprung, Tired, Tyre};
use kn_math::DVec3;
use kn_physics::{BodyId, JointDesc, JointKind, World};
use kn_suspension::damper::{Damper, Oil, Valve};
use kn_suspension::leaf::{DRY, Leaf};
use kn_suspension::spring::Coil;
use kn_suspension::stop::Stop;
use kn_tyre::size::Generated;
use kn_units::{CubicMeters, Kelvin, Meters, MetersPerSecond, Pascals, Radians, SquareMeters};

use super::build::{Corner, Place, body, lump};
use super::design::{Design, Spring};

/// How far a front wheel turns on its kingpin before its carrier stops it, degrees: past any its rack asks of it (34° at the most).
const LOCK: f64 = 50.0;

/// A corner's travel either way from where it stands before its slide ends, m: past its stops.
const TRAVEL: f64 = 0.14;
/// How far over the hub its spring and damper stand on the body, m, and how far its coil's seats are short of that.
pub(super) const MOUNT: f64 = 0.5;
const SEATS: f64 = 0.25;
/// How far it goes before its stops take it, m.
const BUMP: f64 = 0.06;
const REBOUND: f64 = 0.08;

/// A gas damper of a `bore` whose valves crack at the pressures given, pulled out and pushed in: its openings go by its
/// piston's area, so that one twice as big in area is twice as strong at any speed.
fn damper([bore, rebound, bump]: [f64; 3]) -> Damper {
    let size = bore * bore / (0.036 * 0.036);
    let valve = |crack: f64, opens: f64| Valve {
        crack: Pascals::new(crack),
        opens: opens * size,
        ports: SquareMeters::new(1.2e-4 * size),
    };
    Damper {
        bore: Meters::new(bore),
        rod: Meters::new(bore / 3.0),
        pressure: Pascals::new(2.5e6),
        gas: CubicMeters::new(8e-5 * size),
        bleed: SquareMeters::new(2.5e-6 * size),
        rebound: valve(rebound, 1.7e-11),
        bump: valve(bump, 4.8e-11),
        foot: None,
        gap: Meters::new(3e-5),
        friction: 20.0 * size,
        body: Meters::new(0.35),
    }
}

/// What an air spring carries beside a damper of size `shock` on a wheel that carries `load`, N: the rest of it.
pub(super) fn aired(shock: [f64; 3], load: f64) -> f64 {
    let oil = Oil::full(Kelvin::STANDARD_AMBIENT);
    load - damper(shock).push(Meters::new(0.0), MetersPerSecond::new(0.0), oil).0.force
}

/// What each of an axle's springs carries where the vehicle weighs `mass`, kg, and that axle has a `share` of it.
pub(super) fn carried(d: &Design, axle: usize, [mass, front]: [f64; 2]) -> f64 {
    let share = if axle == 0 { front } else { 1.0 - front };
    9.806_65 * (0.5 * mass * share - d.corner.iter().sum::<f64>())
}

/// What stands on a wheel that carries `load`, N, its body at its own height.
pub(super) fn parts(spring: Spring, shock: [f64; 3], load: f64) -> Parts {
    let shock = Shock { damper: damper(shock), oil: Oil::full(Kelvin::STANDARD_AMBIENT), middle: Meters::new(MOUNT) };
    let gas = shock.damper.push(Meters::new(0.0), MetersPerSecond::new(0.0), shock.oil).0.force;
    let foam = |height: f64, share: f64| Stop::foam(SquareMeters::new(3.6e-7 * load * share), Meters::new(height));
    let all = Parts {
        shock: Some(shock),
        bump: Some((foam(0.06, 1.0), Meters::new(MOUNT - BUMP))),
        rebound: Some((foam(0.03, 0.5), Meters::new(MOUNT + REBOUND))),
        ..Parts::default()
    };
    // Its spring is that much longer free.
    match spring {
        Spring::Coil([wire, coil, active]) => {
            let [wire, coil, seated] = [wire, coil, MOUNT - SEATS].map(Meters::new);
            let mut c = Coil { wire, coil, active, free: seated, dead: 0.0 };
            c.free = seated + Meters::new((load - gas) / c.rate().value());
            Parts { coil: Some((c, Meters::new(SEATS))), ..all }
        }
        Spring::Leaf([length, width, thickness, full, graded]) => {
            let [length, width, thickness] = [length, width, thickness].map(Meters::new);
            let l = Leaf { length, width, thickness, full, graded, friction: DRY, held: 0.0 };
            Parts { leaf: Some((l, Meters::new(MOUNT + (load - gas) / l.rate().value()))), ..all }
        }
        // Its own stop is inside the bellows.
        Spring::Air => Parts { bump: None, ..all },
    }
}

/// One corner under the body, whose centre is `centre` from the vehicle's middle on the road.
pub(super) fn corner(
    world: &mut World,
    (chassis, centre): (BodyId, DVec3),
    (d, size): (&Design, &Generated),
    (front, side): (bool, f64),
    place: &Place,
) -> Option<Corner> {
    let x = if front { 0.5 } else { -0.5 };
    let r0 = size.free.value();
    let hub = DVec3::new(x * d.wheelbase, r0, side * 0.5 * d.track);
    let ahead = place.tilt * DVec3::X * place.speed;
    let [knuckle, wheel] = d.corner;
    let still = |m: f64| [m * 0.01; 3];
    let weight = if front { 0.5 * knuckle } else { knuckle };
    let carrier = body(world, (weight, lump(weight)), still(weight), place.pose(hub), [ahead, DVec3::ZERO])?;
    let limits = Some([Meters::new(-TRAVEL), Meters::new(TRAVEL)]);
    let joint = JointDesc::new(JointKind::Slider { limits }, hub - centre, DVec3::ZERO, DVec3::Y);
    world.add_joint(chassis, carrier, &joint).ok()?;
    let ends = [(chassis, hub - centre + DVec3::Y * MOUNT), (carrier, DVec3::ZERO)];
    let axle = usize::from(!front);
    // Made for what it weighs loaded, it stands higher empty.
    let parts = parts(*d.springs.get(axle)?, *d.dampers.get(axle)?, carried(d, axle, d.loaded()));
    let sprung = Sprung::new(world, ends.map(|(body, point)| Hitch { body, point }), parts).ok()?;
    let hinge = |axis| JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, axis);
    let (knuckle, holder) = if front {
        let held = body(world, (weight, lump(weight)), still(weight), place.pose(hub), [ahead, DVec3::ZERO])?;
        let ahead_of = DVec3::X * d.steering.trail;
        let mut pin = hinge(DVec3::Y);
        pin.kind = JointKind::Hinge { limits: Some([-LOCK, LOCK].map(|a| Radians::new(a.to_radians()))) };
        (pin.anchor_parent, pin.anchor_child) = (ahead_of, ahead_of);
        world.add_joint(carrier, held, &pin).ok()?;
        (Some(held), held)
    } else {
        (None, carrier)
    };
    let (rim, wide) = (0.5 * r0, size.width.value());
    let turn = [wheel * r0 * r0 / 2.0, wheel * r0 * r0 / 2.0, wheel * r0 * r0 * 0.8];
    let rolling = [ahead, place.tilt * DVec3::Z * (-place.speed / r0)];
    let shape = DVec3::new(2.0 * rim, 2.0 * rim, wide);
    let turning = body(world, (wheel, shape), turn, place.pose(hub), rolling)?;
    let hub = world.add_joint(holder, turning, &hinge(DVec3::Z)).ok()?;
    let tyre = Tyre::new(world, (turning, hub), DVec3::Z, *size, size.placard).ok()?;
    Some(Corner { tyre, hub, sprung, tired: Tired::new(0.0), carrier, knuckle })
}
