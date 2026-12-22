//! RL-05 as a vehicle: the wagon braked below adhesion decelerates at its brakes' torque over its inertia, the creep
//! rows passing that torque to the rails; and with its wheels locked it slides to rest on Polach's force at full
//! creepage (`rail.md` §2.3, §3.1; Polach 2005), its stop within 2 % of the hand quadrature.

use kn_rail::creep::{Creepage, Railhead, Rolling, STEEL_SHEAR, force};
use kn_rail::hertz::{contact_modulus, patch};
use kn_units::{Kelvin, Meters, MetersPerSecond, Newtons, Pascals, SquareMeters};

use crate::{Lining, Rigging};

use super::wagon::{BODY, R0, SET, SPIN, table, wagon};

const STEP: f64 = 1.0 / 240.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// 10 m/s on level dry rail, each wheelset braked at 2 kN m: the brakes slip on their hinges and the wheels roll, so
/// `(M + 2 I / r²) a = 2 T / r`.
#[test]
fn wagon_braked_below_adhesion_slows_at_its_brakes_rate() {
    let torque = 2_000.0;
    let mut w = wagon(0.0, 10.0, Railhead::Dry);
    w.brake(torque);
    for _ in 0..steps(0.5) {
        w.step();
    }
    let (v0, seconds) = (w.speed(), 2.0);
    for _ in 0..steps(seconds) {
        w.step();
    }
    let measured = (v0 - w.speed()) / seconds;
    let radius = table().at(Meters::new(0.0)).left.radius.value();
    let mass = BODY + 2.0 * SET + 2.0 * SPIN / (radius * radius);
    let hand = 2.0 * torque / radius / mass;
    eprintln!("deceleration {measured:.6} against {hand:.6} m/s², from {v0:.3} m/s; radius {radius:.5} (r0 {R0})");
    assert!((measured - hand).abs() < 5e-3 * hand, "{measured} against {hand}");
}

/// The hand's stop: each wheel locked at creepage one carries Polach's force at its static load, `w = v`, and
/// `x = ∫ v dv / a(v)` by Simpson's rule from rest to `v0`.
fn hand_stop(v0: f64, head: Railhead) -> f64 {
    // `Settings::default`'s standard gravity.
    let g = 9.806_65;
    let mass = BODY + 2.0 * SET;
    let load = mass * g / 4.0;
    let entry = table().at(Meters::new(0.0)).left;
    let modulus = contact_modulus((Pascals::new(210.0e9), 0.28), (Pascals::new(210.0e9), 0.28));
    let p = patch(Newtons::new(load), (1.0 / entry.radius.value(), entry.curvature), modulus).unwrap();
    let adhesion = head.adhesion();
    let decel = |v: f64| {
        let rolling = Rolling {
            load: Newtons::new(load),
            along: p.along,
            across: p.across,
            speed: MetersPerSecond::new(v.max(1e-6)),
            shear: STEEL_SHEAR,
        };
        let creep = Creepage { longitudinal: 1.0, ..Creepage::default() };
        -4.0 * force(&rolling, creep, &adhesion).longitudinal.value() / mass
    };
    let n = 2_000;
    let dv = v0 / f64::from(n);
    let mut sum = 0.0;
    for i in 0..=n {
        let v = dv * f64::from(i);
        let weight = if i == 0 || i == n {
            1.0
        } else if i % 2 == 1 {
            4.0
        } else {
            2.0
        };
        sum += weight * v / decel(v);
    }
    sum * dv / 3.0
}

fn locked_stop(head: Railhead) -> (f64, f64) {
    let v0 = 80.0 / 3.6;
    let mut w = wagon(0.0, v0, head);
    w.brake(1.0e7);
    let start = w.along();
    let mut guard = 0;
    while w.speed() > 1e-3 && guard < steps(200.0) {
        w.step();
        guard += 1;
    }
    (w.along() - start, hand_stop(v0, head))
}

/// From 80 km/h with the wheels locked, on dry rail and on leaves (Arias-Cuevas et al. 2010).
#[test]
fn locked_wagon_slides_to_rest_on_polachs_force() {
    let (dry, dry_hand) = locked_stop(Railhead::Dry);
    let (leaves, leaves_hand) = locked_stop(Railhead::Leaves);
    eprintln!("dry {dry:.2} m against {dry_hand:.2}; leaves {leaves:.2} m against {leaves_hand:.2}");
    assert!((dry - dry_hand).abs() < 0.02 * dry_hand, "dry {dry} against {dry_hand}");
    assert!((leaves - leaves_hand).abs() < 0.02 * leaves_hand, "leaves {leaves} against {leaves_hand}");
}

/// The wagon stands at 11 t an axle, empty, on K-blocks levered for twice that. On a wet rail its brakes full on ask for
/// 0.32 of its weight and lock its wheels, which slide to rest and are ground flat; changed over to half they ask for
/// 0.16, the wheels roll, and it stops on them round in as short a way.
#[test]
fn an_empty_wagon_changed_over_stops_on_round_wheels() {
    let levers = Rigging {
        piston: SquareMeters::new(core::f64::consts::PI * 0.254 * 0.254 / 4.0),
        spring: Newtons::new(1_500.0),
        leverage: 16.0,
        blocks: 4,
        wheelsets: 2,
        lining: Lining::Steady(0.25),
        radius: Meters::new(R0),
    };
    let full = Pascals::new(3.8e5);
    let stop = |rigging: Rigging| {
        let mut w = wagon(0.0, 15.0, Railhead::Wet);
        let from = w.along();
        let mut heat = 0.0;
        while w.speed() > 0.5 && w.along() - from < 400.0 {
            let speed = MetersPerSecond::new(w.speed());
            w.brake(rigging.torque(full, speed, Kelvin::STANDARD_AMBIENT).value());
            w.step();
            heat += w.sets.iter().map(|s| s.brake_heat().value()).sum::<f64>() * STEP;
        }
        let flat = w.sets.iter().flat_map(|s| s.flats()).map(|f| f.chord.value()).fold(0.0, f64::max);
        (w.along() - from, flat, heat)
    };
    let borne = Newtons::new((BODY + 2.0 * SET) * 9.806_65);
    let locked = stop(levers);
    let rolled = stop(levers.weighed(borne, (Newtons::new(3.0e5), 0.5)));
    let energy = 0.5 * (BODY + 2.0 * SET + 2.0 * SPIN / (R0 * R0)) * 15.0 * 15.0;
    println!("locked {locked:?}, changed over {rolled:?}; {energy:.0} J");
    assert!(locked.1 > 0.01 && rolled.1 == 0.0);
    assert!((rolled.0 / locked.0 - 1.0).abs() < 0.05);
    // Rolling, its brakes take the wagon's energy but what creeps away at the rails; locked, nearly none of it.
    assert!(rolled.2 > 0.95 * energy && rolled.2 < energy && locked.2 < 0.2 * energy);
}
