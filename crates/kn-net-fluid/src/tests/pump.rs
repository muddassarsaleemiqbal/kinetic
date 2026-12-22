//! The pump's shaft torque both ways power flows through it (issue #103).

use kn_units::{CubicMetersPerRadian, Pascals, RadiansPerSecond, Seconds};

use super::actuate::slopes_hold;
use super::close;
use crate::Pump;
use kn_net_core::{Ctx, Element, Node};

const CTX: Ctx = Ctx { dt: Seconds::new(1.0), omega: RadiansPerSecond::ZERO };

/// A 10 cc/rev pump, η_hm = 0.9, losing 2 % of its delivery at 150 bar and 157 rad/s.
fn pump() -> Pump {
    let d = CubicMetersPerRadian::from_cc_per_rev(10.0);
    Pump::new(Node::REFERENCE, Node::REFERENCE, d, 0.9, 0.02, Pascals::from_bar(150.0), 157.0)
}

/// At potentials `v` (its first terminal, its second) and shaft speed `rate`: the torque a pump or a motor puts on its
/// shaft along the rotation (its port's effort), and the power its oil gives it, `(p_1 − p_2) q`, `q` its flow from the
/// first terminal to the second.
pub(super) fn at(p: &mut impl Element<f64>, v: [f64; 2], rate: f64) -> (f64, f64) {
    p.set_motion(rate, 0.0);
    let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
    p.eval(&CTX, &v, &mut flows, &mut jac);
    (p.effort(&CTX, &v), (v[0] - v[1]) * flows[0])
}

/// Back-driven as a motor, 150 bar on its inlet and its outlet at the tank, turning at 100 rad/s: a motor gives its
/// shaft `η D Δp` = 0.9 × 10 cc/2π × 150 bar = 21.4859 N·m (Merritt, *Hydraulic Control Systems*, 1967, §3.10), so
/// 2,148.6 W, while the oil gives it `Δp q` = 150 bar × (`D ω` + its leakage, 164.15 mL/s) = 2,462 W. The shaft can
/// never get more than the oil gives (it got `D Δp / η` = 26.53 N·m, 2,652.6 W, before #103). Tolerance 1e-9 on the
/// torque (exact in its law, far from the switch); the power must not pass the oil's by more than rounding.
#[test]
fn a_pump_back_driven_by_its_inlets_pressure_gives_its_shaft_no_more_than_the_oil_gives() {
    let mut p = pump();
    let v = [150e5, 0.0];
    let (effort, oil) = at(&mut p, v, 100.0);
    let shaft = effort * 100.0;
    assert!(shaft <= oil * (1.0 + 1e-12), "the shaft gets {shaft} W of the oil's {oil} W");
    let motor = 0.9 * 10e-6 / core::f64::consts::TAU * 150e5;
    assert!(close(effort, motor, 1e-9), "torque {effort} N·m, a motor's {motor}");
    p.commit(&CTX, &v);
    let taken = p.torque().value();
    assert!(close(taken, -motor, 1e-9), "it takes {taken} N·m from its shaft");
}

/// Across the switch from motor to pump (`Δp ω` through zero), at ±150 bar and every speed from −2 to 2 rad/s
/// (the switch is ±0.17 rad/s wide there) and at ±157 rad/s: the shaft never gets more than the oil gives; the torque
/// along the rotation never rises with the speed (the drive line's damping `≥ 0`), nor by more a step than its
/// steepest slope, `D Δp² / w` at `Δp ω = 0` (`w` = 0.01 × 150 bar × 157 rad/s), allows; and across −200 to 200 bar
/// at ±1 and ±0.05 rad/s it never rises with the outlet's pressure (the oil's side of the line keeps its sign).
#[test]
pub(super) fn the_switch_from_motor_to_pump_is_monotone_and_gives_no_energy() {
    across_the_switch(&mut pump(), 10e-6 / core::f64::consts::TAU, 0.01 * 150e5 * 157.0);
}

/// [`the_switch_from_motor_to_pump_is_monotone_and_gives_no_energy`]'s sweep, for a pump or a motor of `d` m³/rad whose
/// switch is `width` Pa·rad/s wide: the oil's pressure is on its first terminal or its second, and its torque along the
/// rotation must fall as the second's rises.
pub(super) fn across_the_switch(p: &mut impl Element<f64>, d: f64, width: f64) {
    for dp in [-150e5, 150e5] {
        let v = if dp < 0.0 { [-dp, 0.0] } else { [0.0, dp] };
        let steepest = d * dp * dp / width;
        let speeds = (-2000..=2000).map(|i| f64::from(i) * 1e-3).chain([-157.0, 157.0]);
        let mut last: Option<(f64, f64)> = None;
        for rate in speeds {
            let (effort, oil) = at(p, v, rate);
            let shaft = effort * rate;
            assert!(shaft <= oil + 1e-9 * oil.abs() + 1e-12, "{dp} Pa, {rate} rad/s: {shaft} W of {oil} W");
            if let Some((r0, e0)) = last.filter(|&(r0, _)| rate > r0 && rate - r0 < 0.01) {
                assert!(effort <= e0, "{dp} Pa: the torque rises from {e0} to {effort} N·m at {rate} rad/s");
                let most = steepest * (rate - r0) * (1.0 + 1e-6) + 1e-12;
                assert!(e0 - effort <= most, "{dp} Pa: the torque falls {} N·m by {rate} rad/s", e0 - effort);
            }
            last = Some((rate, effort));
        }
    }
    for rate in [-1.0, -0.05, 0.05, 1.0] {
        let mut last = f64::INFINITY;
        for i in -2000..=2000 {
            let (effort, _) = at(p, [200e5, 200e5 + f64::from(i) * 1e4], rate);
            assert!(effort < last, "{rate} rad/s: the torque rises with the pressure at {} bar", f64::from(i) * 0.1);
            last = effort;
        }
    }
}

/// A pump that draws its oil in starves as the pressure at its inlet falls, by what the oil's own air takes up: by hand, `1/(1 + 0.09 ·
/// (p_a − p)/(p − 2 kPa))` of its delivery. Its slopes are its flows', full, starved and worn.
#[test]
fn a_pump_starves_behind_a_vacuum() {
    let (cc, bar) = (CubicMetersPerRadian::from_cc_per_rev(20.0), Pascals::from_bar(200.0));
    let mut pump = Pump::new(Node::REFERENCE, Node::REFERENCE, cc, 0.9, 0.05, bar, 150.0).drawing();
    pump.set_motion(150.0, 0.0);
    for (under, full) in
        [(0.0, 1.0), (-0.5 * 101_325.0, 0.914), (-0.8 * 101_325.0, 0.7146), (-0.95 * 101_325.0, 0.2614)]
    {
        pump.commit(&CTX, &[under, under]);
        println!("{under:.0} Pa: {:.3} full", pump.full());
        assert!((pump.full() - full).abs() < 2e-3, "{} for {full} at {under}", pump.full());
        assert!((pump.flow().value() / (cc.value() * 150.0) - full).abs() < 2e-3);
    }
    let points = [[2e5, 100e5], [-3e4, 100e5], [-8e4, 5e5]];
    slopes_hold("a drawing pump", &pump, &points);
    pump.set_wear(8.0);
    slopes_hold("a worn one", &pump, &points);
}
