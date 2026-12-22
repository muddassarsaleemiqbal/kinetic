//! Motors from their catalogue lines (EM-08): what the fit was given comes back, and so does what it was not, their efficiency at part
//! load.

use kn_units::{Hertz, Kelvin, Radians, RadiansPerSecond, Volts, Watts};

use super::{FittedMotor, MotorPlate};
use crate::motor_tests::{DT, OMEGA, PHASE, bus};
use crate::{InductionMotor, MotorCircuit};
use kn_net_core::{Domain, PortMotion};

/// Twelve cast-iron motors of four poles at 400 V and 50 Hz (ABB, *Low voltage process performance motors*, catalogue of
/// April 2016, the 1,500 r/min tables of IE2 and IE3): kW, r/min, efficiency at full, three-quarter and half load, %, power factor,
/// `I_s/I_n`, `T_l/T_n` and `T_b/T_n`; and how near the circuit comes to them, %.
const MOTORS: [([f64; 9], f64); 12] = [
    ([1.1, 1435.0, 83.6, 84.1, 82.4, 0.80, 6.5, 2.4, 3.4], 7.0),
    ([5.5, 1460.0, 89.0, 89.8, 88.9, 0.80, 6.7, 2.2, 3.2], 1.5),
    ([15.0, 1470.0, 91.4, 92.3, 92.2, 0.83, 7.1, 2.6, 3.0], 1.0),
    ([37.0, 1479.0, 93.4, 93.9, 93.4, 0.84, 7.1, 2.6, 2.9], 0.1),
    ([75.0, 1484.0, 94.5, 94.7, 94.4, 0.85, 6.9, 2.5, 2.8], 0.1),
    ([200.0, 1486.0, 95.6, 95.6, 95.3, 0.86, 7.2, 2.5, 2.9], 0.1),
    ([1.1, 1443.0, 84.1, 84.6, 83.5, 0.76, 5.2, 3.4, 4.2], 12.0),
    ([5.5, 1463.0, 89.6, 89.8, 88.7, 0.74, 7.6, 2.8, 3.9], 3.0),
    ([15.0, 1477.0, 92.1, 92.4, 91.6, 0.82, 8.2, 3.0, 3.7], 0.1),
    ([37.0, 1482.0, 93.9, 94.1, 93.8, 0.83, 7.2, 3.1, 3.1], 0.1),
    ([75.0, 1485.0, 95.0, 95.2, 94.8, 0.86, 6.4, 2.3, 2.8], 0.1),
    ([200.0, 1487.0, 96.0, 96.4, 96.4, 0.86, 6.8, 2.4, 3.0], 0.1),
];

fn plate([kw, rpm, full, _, _, factor, current, start, peak]: [f64; 9]) -> MotorPlate {
    MotorPlate {
        power: Watts::new(1e3 * kw),
        volts: Volts::new(400.0),
        frequency: Hertz::new(50.0),
        speed: RadiansPerSecond::from_rpm(rpm),
        efficiency: 0.01 * full,
        power_factor: factor,
        start_current: current,
        start_torque: start,
        peak_torque: peak,
    }
}

/// The motor on a stiff supply at `rate`, warm: its line current, A, its air-gap torque, N·m, and the power it draws, W and var.
fn runs(motor: &FittedMotor, rate: RadiansPerSecond, at: Kelvin) -> (f64, f64, f64, f64) {
    let mut b = bus(PHASE, OMEGA);
    let [x, y, z] = b.lines;
    let star = b.net.node(Domain::Electric);
    let mut m = InductionMotor::star([x, y, z, star], motor.circuit);
    m.set_winding_temperature(at);
    m.set_cage_temperature(at);
    let m = b.net.add(m);
    b.net.set_motion(m, PortMotion::Turning { angle: Radians::ZERO, rate });
    b.net.step(DT).unwrap();
    let m = b.net.get(m).unwrap();
    (m.currents()[0].value(), m.torque().value(), m.input().re, m.input().im)
}

/// On the network, warm, at the plate's speed each gives the plate's power at its shaft with the plate's efficiency, power factor
/// and current; locked, its current and its torque. From 15 kW up a circuit with two cages has them all to a tenth of a
/// percent or one; the smallest are the nearest there is, by what `miss` says. Slowed to its load, each has the catalogue's efficiency
/// at three-quarter and half load within 1.2 points, which no fit was told.
#[test]
fn catalogue_motors_do_what_their_lines_say() {
    let at = Kelvin::from_celsius(90.0).unwrap();
    for (line, within) in MOTORS {
        let p = plate(line);
        let motor = p.fit(at).unwrap();
        let [kw, _, full, three, half, factor, start, locked, _] = line;
        println!("{kw} kW: misses {:.2} %, {:?}", 100.0 * motor.miss, motor.circuit);
        assert!(100.0 * motor.miss < within, "{kw} kW: {}", motor.miss);
        let near = |got: f64, want: f64, what: &str| {
            assert!((got / want - 1.0).abs() < 0.01 * within + 1e-4, "{kw} kW {what}: {got} against {want}");
        };
        let rated = 1e3 * kw / p.speed.value();
        let (amps, torque, watts, vars) = runs(&motor, p.speed, at);
        near(torque - motor.drag.value(), rated, "torque");
        near((torque - motor.drag.value()) * p.speed.value() / watts, 0.01 * full, "efficiency");
        near(watts / watts.hypot(vars), factor, "power factor");
        let (first, pull, ..) = runs(&motor, RadiansPerSecond::ZERO, at);
        let amperes = 1e3 * kw / (0.01 * full * factor * 3.0 * PHASE);
        near(amps, amperes, "current");
        near(first / amperes, start, "starting current");
        near(pull / rated, locked, "starting torque");
        for (load, percent) in [(0.75, three), (0.5, half)] {
            let field = 0.5 * OMEGA;
            let (mut slow, mut fast) = (p.speed.value(), field);
            for _ in 0..50 {
                let mid = 0.5 * (slow + fast);
                let more = runs(&motor, RadiansPerSecond::new(mid), at).1 - motor.drag.value() > load * rated;
                if more { slow = mid } else { fast = mid }
            }
            let (_, torque, watts, _) = runs(&motor, RadiansPerSecond::new(slow), at);
            let got = 100.0 * (torque - motor.drag.value()) * slow / watts;
            println!("  at {load}: {got:.1} % against {percent}");
            assert!((got - percent).abs() < 1.2, "{kw} kW at {load}: {got} against {percent}");
        }
    }
}

/// Two poles and six are read off the speed, and a plate that cannot be is turned away: faster than any field, or slipping more than
/// its efficiency allows.
#[test]
fn a_plate_that_cannot_be_is_turned_away() {
    let at = Kelvin::STANDARD_AMBIENT;
    let good = plate(MOTORS[4].0);
    let poles =
        |rpm: f64| MotorPlate { speed: RadiansPerSecond::from_rpm(rpm), ..good }.fit(at).map(|m| m.circuit.poles);
    assert_eq!([2970.0, 1484.0, 988.0].map(poles), [Some(2), Some(4), Some(6)]);
    assert_eq!([3000.0, 1400.0].map(poles), [None, None]);
    assert!(MotorPlate { efficiency: 1.02, ..good }.fit(at).is_none());
    assert!(MotorPlate { start_torque: f64::NAN, ..good }.fit(at).is_none());
}

/// A rotor with two cages is one whose resistance rises and whose reactance falls with the slip: both cages side by side by
/// their resistances when it hardly slips, by their reactances when it slips fast.
#[test]
fn two_cages_are_one_that_changes_with_the_slip() {
    let motor: MotorCircuit = plate(MOTORS[4].0).fit(Kelvin::STANDARD_AMBIENT).unwrap().circuit;
    let outer = motor.outer.unwrap();
    let side = |a: f64, b: f64| a * b / (a + b);
    let (r, _) = motor.rotor(0.0, 1.0);
    let (_, x) = motor.rotor(1e4, 1.0);
    assert!((r / side(motor.r2.value(), outer.r.value()) - 1.0).abs() < 1e-9, "{r}");
    assert!((x / side(motor.x2.value(), outer.x.value()) - 1.0).abs() < 1e-6, "{x}");
    let (r1, x1) = motor.rotor(1.0, 1.0);
    let (_, x0) = motor.rotor(0.0, 1.0);
    assert!(r1 > 1.5 * r && x1 < 0.8 * x0, "{r} to {r1}, {x0} to {x1}");
}
