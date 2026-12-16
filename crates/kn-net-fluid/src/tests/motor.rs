//! The hydraulic motor's shaft torque both ways power flows through it (issue #106).

use kn_units::{CubicMetersPerRadian, Pascals, RadiansPerSecond, Seconds};

use super::close;
use super::pump::{across_the_switch, at};
use crate::HydraulicMotor;
use kn_net_core::{Ctx, Element, Node};

const CTX: Ctx = Ctx { dt: Seconds::new(1.0), omega: RadiansPerSecond::ZERO };

/// A 10 cc/rev motor, η_hm = 0.9, passing 2 % of its swallowed flow at 150 bar and 157 rad/s.
fn motor() -> HydraulicMotor {
    let d = CubicMetersPerRadian::from_cc_per_rev(10.0);
    HydraulicMotor::new(Node::REFERENCE, Node::REFERENCE, d, 0.9, 0.02, Pascals::from_bar(150.0), 157.0)
}

/// Overrun by its load, turning forward at 100 rad/s with its inlet A at the tank and its outlet B held at 150 bar (a
/// counterbalance valve or a relief): it pumps against B, and a pump's shaft torque is `D Δp / η` = 10 cc/2π ×
/// 150 bar / 0.9 = 26.5258 N·m against the rotation (Merritt, *Hydraulic Control Systems*, 1967, §3.10), so the shaft
/// gives 2,652.6 W, while the oil gets `Δp q` = 150 bar × (`D ω` less its leakage, 154.16 mL/s) = 2,312.4 W. The oil
/// can never get more than the shaft gives (it took `η D Δp` = 21.4859 N·m, 2,148.6 W, before #106). Tolerance 1e-9 on
/// the torque (exact in its law, far from the switch); the oil's power must not pass the shaft's by more than rounding.
#[test]
fn a_motor_overrun_by_its_load_gives_its_oil_no_more_than_the_shaft_gives() {
    let mut m = motor();
    let v = [0.0, 150e5];
    let (effort, oil) = at(&mut m, v, 100.0);
    let shaft = effort * 100.0;
    assert!(shaft <= oil * (1.0 + 1e-12), "the oil gets {} W of the shaft's {} W", -oil, -shaft);
    let pump = -10e-6 / core::f64::consts::TAU * 150e5 / 0.9;
    assert!(close(effort, pump, 1e-9), "torque {effort} N·m, a pump's {pump}");
    m.commit(&CTX, &v);
    let given = m.torque().value();
    assert!(close(given, pump, 1e-9), "it gives its shaft {given} N·m");
}

/// Across the switch from pump to motor (`Δp ω` through zero), as the pump's
/// ([`super::pump::the_switch_from_motor_to_pump_is_monotone_and_gives_no_energy`]): at ±150 bar across −2 to 2 rad/s
/// and at ±157 rad/s the shaft never gets more than the oil gives nor the oil more than the shaft gives, the torque
/// along the rotation never rises with the speed nor steps past `D Δp² / w`, and across ±200 bar it falls as B's
/// pressure rises.
#[test]
fn the_switch_from_pump_to_motor_is_monotone_and_gives_no_energy() {
    across_the_switch(&mut motor(), 10e-6 / core::f64::consts::TAU, 0.01 * 150e5 * 157.0);
}
