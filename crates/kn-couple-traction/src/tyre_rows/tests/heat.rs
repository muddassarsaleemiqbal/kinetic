//! Brake heat (`tyres-tracks-rail.md` §8.1): the test sedan braked from 20 m/s at 400 N·m a wheel, short of locking,
//! each brake heating a disc of 4.6 kJ/K (about 10 kg of cast iron) that loses nothing. Two checks:
//!
//! - **The books.** The discs' heat, `Σ C ΔT`, is the brakes' heat summed over the steps, `Σ P h`: the network's
//!   backward Euler puts each step's source in whole (`kn-net-heat`'s first-law test).
//! - **Where the motion went.** The car's kinetic energy, its wheels' spin with it, goes into the brakes, the tyres'
//!   rolling resistance and their longitudinal slip. By hand: each wheel's force is `F_x = (τ − I a / r) / r`
//!   (the brake's torque less what slows the wheel's own spin), it slips at the brush's `κ(F_x, F_z)`, so its tread
//!   turns `F_x κ d` into heat over the stop's distance `d`; its rolling resistance takes `f_rr(F_z, v) F_z (r_l / r)`
//!   a metre (the row's cap `f_rr F_z r_l` over the hub's turn `1 / r` a metre), `F_z` the static load moved by the
//!   steady pitch transfer `m a h / L`. The brakes' share is what is left (Gillespie, *Fundamentals of Vehicle
//!   Dynamics*, 1992, ch. 3, the energy of a stop).

use kn_math::DVec3;
use kn_net_core::{Domain, Network};
use kn_net_heat::HeatCapacity;
use kn_tyre::brush::Slip;
use kn_units::{JoulesPerKelvin, Kelvin, Meters, MetersPerSecond, NewtonMeters, Newtons, Pascals, Radians, Seconds};

use super::car::{KNUCKLE, MASS, WHEEL, WHEELBASE, sedan_at};
use crate::Plane;
use crate::tyre_rows::BrakeHeat;

const STEP: f64 = 1.0 / 240.0;
const START: f64 = 20.0;
const SETTLE: f64 = 2.0;
const TORQUE: f64 = 400.0;
/// A disc's heat capacity, J/K.
const DISC: f64 = 4600.0;
/// The wheel's spin inertia (`car::build`).
const SPIN: f64 = 1.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// The car's kinetic energy: every body's translation, and the wheels' spin about their axles (the bodies' other
/// turning, the pitch, holds well under a joule).
fn kinetic(car: &super::car::Car) -> f64 {
    let sprung = MASS - 4.0 * (WHEEL + KNUCKLE);
    let mut sum = 0.5 * sprung * car.world.velocity(car.body).unwrap().0.length_squared();
    for t in &car.tyres {
        let (lin, ang) = car.world.velocity(t.wheel).unwrap();
        let axle = car.world.pose(t.wheel).unwrap().rotation * DVec3::Z;
        sum += 0.5 * (WHEEL + KNUCKLE) * lin.length_squared() + 0.5 * SPIN * ang.dot(axle).powi(2);
    }
    sum
}

/// The slip at which `law`'s brush gives the longitudinal force `force` under `load`, by bisection.
fn slip_for(law: &kn_tyre::load::LoadLaw, pressure: Pascals, force: f64, load: f64) -> f64 {
    let brush = law.brush(Newtons::new(load), pressure, Meters::new(0.05), 1.0);
    let along = |s: f64| brush.force(Slip { x: s, y: 0.0 }, Newtons::new(load), 1.0).force[0].value().abs();
    let (mut lo, mut hi) = (0.0, 0.5);
    for _ in 0..80 {
        let mid = (lo + hi) / 2.0;
        if along(mid) < force.abs() { lo = mid } else { hi = mid }
    }
    (lo + hi) / 2.0
}

#[test]
fn a_braked_sedans_brakes_heat_their_discs_by_the_motion_the_tyres_did_not_take() {
    let road = Plane::slope(Radians::new(0.0));
    let mut car = sedan_at(Radians::new(0.0), START);
    for _ in 0..steps(SETTLE) {
        car.step(&road);
    }
    let mut net = Network::<f64>::default();
    let ambient = Kelvin::new(300.0).unwrap();
    let mut discs = Vec::new();
    let mut brakes = Vec::new();
    for t in &mut car.tyres {
        let node = net.node(Domain::Thermal);
        discs.push(net.add(HeatCapacity::new(node, JoulesPerKelvin::new(DISC), ambient)));
        brakes.push(BrakeHeat::new(&mut net, node));
        t.set_brake(NewtonMeters::new(TORQUE));
    }
    let height = car.world.pose(car.body).unwrap().position.y;
    let (start, from) = (kinetic(&car), car.at());
    let mut booked = 0.0;
    for _ in 0..steps(15.0) {
        car.step(&road);
        for (t, b) in car.tyres.iter().zip(&brakes) {
            assert!(b.feed(&mut net, t));
            booked += t.brake_heat().value() * STEP;
        }
        net.step(Seconds::new(STEP)).unwrap();
        if car.world.velocity(car.body).unwrap().0.length() < 1e-3 {
            break;
        }
    }
    let lost = start - kinetic(&car);
    let distance = libm::hypot(car.at().x - from.x, car.at().z - from.z);
    let held: f64 = discs.iter().map(|&d| DISC * (net.get(d).unwrap().temperature().value() - 300.0)).sum();
    assert!((held - booked).abs() <= 1e-9 * booked, "the discs hold {held} J of the brakes' {booked} J");

    // By hand: the steady deceleration of a stop over `distance`, its pitch transfer, each wheel's force and slip.
    let decel = START * START / (2.0 * distance);
    let size = *car.tyres[0].size();
    let pressure = Pascals::new(size.placard.value());
    let transfer = MASS * decel * height / WHEELBASE / 2.0;
    let mut tyres = 0.0;
    for (k, t) in car.tyres.iter().enumerate() {
        let load = MASS * 9.81 / 4.0 + if k < 2 { transfer } else { -transfer };
        let radius = t.state.radius;
        let loaded = car.world.pose(t.wheel).unwrap().position.y;
        let force = (TORQUE - SPIN * decel / radius) / radius;
        let slip = slip_for(&size.load, pressure, force, load);
        tyres += force * slip / (1.0 + slip) * distance;
        // The rolling resistance over the stop, `v² = v₀² − 2 a x` along it.
        let n = 400_u32;
        tyres += (0..n)
            .map(|i| {
                let x = (f64::from(i) + 0.5) / f64::from(n) * distance;
                let v = libm::sqrt((START * START - 2.0 * decel * x).max(0.0));
                let carcass = Kelvin::new(323.15).unwrap();
                let f = size.rolling.coefficient_at(Newtons::new(load), pressure, MetersPerSecond::new(v), carcass);
                f * load * loaded / radius * distance / f64::from(n)
            })
            .sum::<f64>();
    }
    let hand = lost - tyres;
    println!(
        "brake heat: stopped in {distance:.2} m, {lost:.0} J of motion lost; brakes {booked:.0} J, by hand {hand:.0} J \
         ({tyres:.0} J to the tyres)"
    );
    assert!((booked - hand).abs() <= 0.005 * lost, "{booked} J against {hand} J");
}
