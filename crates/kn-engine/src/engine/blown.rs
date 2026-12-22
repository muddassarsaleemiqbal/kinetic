//! A petrol four with a supercharger on its crank, beside the same one breathing for itself and with its turbocharger.

use core::f64::consts::PI;

use super::knock::petrol;
use super::*;
use crate::air::{Blower, Moves};

const DT: f64 = 1.0 / 240.0;

/// The 2.0 L four with `blower` in its turbocharger's place, or with neither.
fn four(blower: Option<Blower>) -> EngineSpec {
    let mut spec = petrol(98.0, 15.0, true, 1.5e5);
    spec.air.turbo = None;
    spec.air.tailpipe = 2.5e-3;
    spec.boost = None;
    spec.air.blower = blower;
    spec
}

/// The engine held at `rpm` for four seconds with its throttle at `demand`, and its mean torque over the last.
fn held(spec: EngineSpec, rpm: f64, demand: f64) -> (Engine, f64) {
    let omega = rpm * PI / 30.0;
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut torque = 0.0;
    for k in 0..960_u32 {
        let out = e.step(&Inputs::warm(f64::from(k) * omega * DT, omega, DT, demand));
        if k >= 720 {
            torque += (out.torque - out.damping * omega) / 240.0;
        }
    }
    (e, torque)
}

/// Rotors by hand: 1 L a turn at 10,000 rpm from 1 bar up to 1.5: a Roots blower takes `V n (p₂ − p₁)` = 8.33 kW and heats
/// its air by that over `ṁ c_p`; a twin-screw, squeezing by 1.35 inside, 43.0 kJ for each cubic metre against 50.0.
#[test]
fn a_twin_screw_works_less_than_a_roots_for_the_same_boost() {
    let omega = 10_000.0 * PI / 30.0;
    let [roots, screw] =
        [Blower::roots(1e-3, 1.0), Blower::screw(1e-3, 1.0)].map(|b| b.rotors(omega, (1e5, 293.15), 1.5e5).unwrap());
    let turns = 1e4 / 60.0;
    assert!((roots.power / (1e-3 * turns * 5e4) - 1.0).abs() < 1e-9, "{roots:?}");
    assert!((roots.outlet - 293.15 - roots.power / (roots.flow * 1010.0)).abs() < 1e-9);
    assert!((screw.power / (1e-3 * turns * 43.0e3) - 1.0).abs() < 2e-3, "{screw:?}");
    assert!(screw.outlet < roots.outlet && screw.flow > roots.flow);
}

/// A 1 L Roots at two turns of the crank's blows the four at 2,500 rpm to more than 1.3 bar and gives a fifth more
/// torque, its own drive paid. Its boost is what lets the air it carries, less its leak, into the cylinders: the plenum's
/// flow in and out agree to 1 %. At a cruise's throttle its flap has it turn for less than a third of its work.
#[test]
fn a_supercharged_four_pulls_harder_and_pays_for_it() {
    let blower = Blower::roots(1e-3, 2.0);
    let (e, pulls) = held(four(Some(blower)), 2500.0, 1.0);
    let (_, breathes) = held(four(None), 2500.0, 1.0);
    let air = e.air;
    assert!(air.p_boost > 1.3e5 && pulls > 1.2 * breathes, "{} Pa, {pulls} against {breathes} N·m", air.p_boost);
    assert!((air.flow / air.flow_in - 1.0).abs() < 0.01 && (air.flow_in / air.flow_cylinders - 1.0).abs() < 0.01);
    let omega = 2500.0 * PI / 30.0;
    assert!((air.torque_blower * omega * blower.mechanical / air.power_compressor - 1.0).abs() < 1e-9);

    let (cruising, _) = held(four(Some(blower)), 2500.0, 0.015);
    assert!(cruising.air.power_compressor < 0.33 * air.power_compressor, "{} W", cruising.air.power_compressor);
}

/// The throttle opened at 2,000 rpm: the supercharger's boost is nine tenths there in a fifth of a second, as
/// long as the four takes to fill its plenum and manifold; the turbocharger's takes more than twice that. A wheel on a step-up gear raises its head with the
/// speed: more than two and a half times at twice.
#[test]
fn a_supercharger_does_not_lag() {
    let answers = |spec: EngineSpec| {
        let omega = 2000.0 * PI / 30.0;
        let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
        let mut boost = Vec::new();
        for k in 0..2400_u32 {
            let demand = if k < 960 { 0.015 } else { 1.0 };
            e.step(&Inputs::warm(f64::from(k) * omega * DT, omega, DT, demand));
            boost.push(e.air.p_intake);
        }
        let (from, to) = (boost[959], boost[2399]);
        let there = boost[960..].iter().position(|p| *p >= from + 0.9 * (to - from)).unwrap();
        f64::from(u32::try_from(there).unwrap()) * DT
    };
    let turbo = answers(petrol(98.0, 15.0, true, 1.5e5));
    let blown = answers(four(Some(Blower::roots(1e-3, 2.0))));
    assert!(blown < 0.25 && turbo > 2.0 * blown, "{blown} s against {turbo}");

    let wheel = Blower {
        moves: Moves::Wheel(crate::air::Compressor::typical(0.085)),
        ratio: 20.0,
        mechanical: 0.93,
        bypass: 0.0,
    };
    let heads =
        [2000.0, 4000.0].map(|rpm| (held(four(Some(wheel)), rpm, 1.0).0.air.p_boost / 1.0e5).powf(2.0 / 7.0) - 1.0);
    assert!(heads[1] > 2.5 * heads[0], "{heads:?}");
}
