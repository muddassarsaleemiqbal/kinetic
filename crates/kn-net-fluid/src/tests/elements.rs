//! The hydraulic motor and the accumulator against their hand laws.

use kn_units::{CubicMeters, CubicMetersPerRadian, Pascals, RadiansPerSecond, Seconds};

use super::close;
use crate::{Accumulator, HydraulicMotor};
use kn_net_core::{Ctx, Element, Node};

const CTX: Ctx = Ctx { dt: Seconds::new(1.0), omega: RadiansPerSecond::ZERO };

/// A 50 cc/rev motor (η_hm = 0.92, no slip) with 200 bar across it gives `η D_rev Δp / 2π`
/// = 0.92 × 50e-6 × 200e5 / 2π = 146.4225 N·m, and turning at 10 rad/s it swallows `D ω` = 50e-6/2π × 10
/// = 79.577 mL/s. Tolerance 1e-9 (both are exact in its law).
#[test]
fn a_hydraulic_motor_gives_its_torque_and_swallows_its_displacement() {
    let d = CubicMetersPerRadian::from_cc_per_rev(50.0);
    let mut motor =
        HydraulicMotor::new(Node::REFERENCE, Node::REFERENCE, d, 0.92, 0.0, Pascals::from_bar(200.0), 100.0);
    let v = [200e5, 0.0];
    assert!(close(motor.effort(&CTX, &v), 146.422_547_644_5, 1e-9), "torque {}", motor.effort(&CTX, &v));
    motor.set_motion(10.0, 0.0);
    let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
    motor.eval(&CTX, &v, &mut flows, &mut jac);
    assert!(close(flows[0], 50e-6 / core::f64::consts::TAU * 10.0, 1e-9), "flow {}", flows[0]);
    assert!(close(-flows[1], flows[0], 1e-15));
}

/// A 10 L accumulator precharged to 50 bar absolute, filled to 100 bar absolute, holds
/// `V₀ (1 − (p₀/p)^(1/1.4))` = 10 × (1 − 0.5^0.7143) = 3.9049 L (adiabatic nitrogen). Tolerance 0.1 % (the
/// precharge knee's smoothing moves it by about 1e-7).
#[test]
fn an_accumulator_holds_its_polytropic_volume() {
    let atm = 101_325.0;
    let acc = Accumulator::new(Node::REFERENCE, CubicMeters::new(0.01), Pascals::new(50e5 - atm));
    let (mut flows, mut jac) = ([0.0; 1], [0.0; 1]);
    acc.eval(&CTX, &[100e5 - atm], &mut flows, &mut jac);
    assert!(close(flows[0], 3.904_931_7e-3, 1e-3), "held {} m³", flows[0]);
    // Below its precharge it takes in nothing.
    let (mut low, mut jl) = ([0.0; 1], [0.0; 1]);
    acc.eval(&CTX, &[30e5 - atm], &mut low, &mut jl);
    assert!(low[0].abs() < 1e-9, "below precharge {} m³", low[0]);
}
