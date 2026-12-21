//! The hydraulic motor, the accumulator and the hose against their hand laws.

use kn_units::{CubicMeters, CubicMetersPerRadian, Pascals, RadiansPerSecond, Seconds};

use super::close;
use crate::{Accumulator, Fluid, Hose, HydraulicMotor};
use kn_net_core::{Ctx, Element, Node};

const CTX: Ctx = Ctx { dt: Seconds::new(1.0), omega: RadiansPerSecond::ZERO };

/// A 50 cc/rev motor (η_hm = 0.92, no slip) turning at 10 rad/s with 200 bar across it gives `η D_rev Δp / 2π`
/// = 0.92 × 50e-6 × 200e5 / 2π = 146.4225 N·m (at 10 rad/s it is far outside the switch to pumping, `docs/decisions.md`
/// §119), and it swallows `D ω` = 50e-6/2π × 10 = 79.577 mL/s. Tolerance 1e-9 (both are exact in its law).
#[test]
fn a_hydraulic_motor_gives_its_torque_and_swallows_its_displacement() {
    let d = CubicMetersPerRadian::from_cc_per_rev(50.0);
    let mut motor =
        HydraulicMotor::new(Node::REFERENCE, Node::REFERENCE, d, 0.92, 0.0, Pascals::from_bar(200.0), 100.0);
    let v = [200e5, 0.0];
    motor.set_motion(10.0, 0.0);
    assert!(close(motor.effort(&CTX, &v), 146.422_547_644_5, 1e-9), "torque {}", motor.effort(&CTX, &v));
    let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
    motor.eval(&CTX, &v, &mut flows, &mut jac);
    assert!(close(flows[0], 50e-6 / core::f64::consts::TAU * 10.0, 1e-9), "flow {}", flows[0]);
    assert!(close(-flows[1], flows[0], 1e-15));
}

/// A 10 L accumulator precharged to 50 bar absolute, filled to 100 bar absolute, holds
/// `V₀ (1 − (p₀/p)^(1/n))`: 10 × (1 − 0.5^0.7143) = 3.9049 L for adiabatic nitrogen (`n = 1.4`), and 10 × (1 − 0.5)
/// = 5.000 L charged slowly (isothermal, `n = 1`) (ISO 5596; validation case HYD-06). Tolerance 0.1 % (the
/// precharge knee's smoothing moves it by about 1e-7).
#[test]
fn an_accumulator_holds_its_polytropic_volume() {
    let atm = 101_325.0;
    let acc = Accumulator::new(Node::REFERENCE, CubicMeters::new(0.01), Pascals::new(50e5 - atm));
    let (mut flows, mut jac) = ([0.0; 1], [0.0; 1]);
    acc.eval(&CTX, &[100e5 - atm], &mut flows, &mut jac);
    assert!(close(flows[0], 3.904_931_7e-3, 1e-3), "held {} m³", flows[0]);
    let slow = Accumulator::new(Node::REFERENCE, CubicMeters::new(0.01), Pascals::new(50e5 - atm)).isothermal();
    let (mut iso, mut ji) = ([0.0; 1], [0.0; 1]);
    slow.eval(&CTX, &[100e5 - atm], &mut iso, &mut ji);
    assert!(close(iso[0], 5.0e-3, 1e-3), "held isothermally {} m³", iso[0]);
    // Below its precharge it takes in nothing.
    let (mut low, mut jl) = ([0.0; 1], [0.0; 1]);
    acc.eval(&CTX, &[30e5 - atm], &mut low, &mut jl);
    assert!(low[0].abs() < 1e-9, "below precharge {} m³", low[0]);
}

/// Darcy-Weisbach line losses (validation case HYD-02; White, *Fluid Mechanics*, 7th ed., sections 6.4 and 6.6):
/// - laminar: ISO VG 46 oil (870 kg/m³, 0.026 Pa·s) at 15 L/min through 10 mm × 2 m, `Re` = 1,065, loses
///   Hagen-Poiseuille's `128 μ L Q / (π d⁴)` = 0.5297 bar;
/// - turbulent: diesel (835 kg/m³, 0.0029 Pa·s) at 30 L/min through 12 mm × 5 m, `Re` = 15,275, `ε` = 1.5 µm:
///   Haaland gives `f` = 0.02775 and `Δp = f (L/d) ρ v² / 2` = 0.9436 bar.
///
/// The hose is given each pressure drop and must pass the flow: 15 and 30 L/min. Tolerances 0.1 % laminar (exact in
/// its law) and 0.5 % turbulent (the same formula; Haaland is itself within 2 % of Colebrook-White).
#[test]
fn a_hose_loses_hagen_poiseuille_laminar_and_haaland_turbulent() {
    use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds};
    let fluid = |rho, mu| Fluid {
        density: KilogramsPerCubicMeter::new(rho),
        viscosity: PascalSeconds::new(mu),
        ..crate::HYDRAULIC_OIL
    };
    let pass = |hose: &Hose, dp: f64| {
        let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
        hose.eval(&CTX, &[dp, 0.0], &mut flows, &mut jac);
        -flows[1] * 60_000.0
    };
    let oil = Hose::new(Node::REFERENCE, Node::REFERENCE, Meters::new(0.01), Meters::new(2.0), fluid(870.0, 0.026));
    let laminar = pass(&oil, 0.529_668e5);
    assert!(close(laminar, 15.0, 1e-3), "laminar {laminar} L/min");
    let fuel = Hose::new(Node::REFERENCE, Node::REFERENCE, Meters::new(0.012), Meters::new(5.0), fluid(835.0, 0.0029));
    let turbulent = pass(&fuel, 0.943_619e5);
    assert!(close(turbulent, 30.0, 5e-3), "turbulent {turbulent} L/min");
}

/// A round orifice's laminar transition follows its own size and the fluid (issue #142; Merritt, *Hydraulic Control
/// Systems*, section 3.2, `δ` = 0.2 after Wuest):
/// - turbulent at low pressure: 50 mm² holed in a radiator under 0.16 m of coolant (1,632 Pa) passes
///   `Cd A √(2 Δp / ρ)` = 0.61 × 50e-6 × √(2 × 1632 / 1040) = 54.04 mL/s (its Reynolds number is about 14,000);
/// - laminar: oil (0.026 Pa·s) through 0.1 mm² (`d` = 0.357 mm) at 7 Pa, a hundredth of its 709 Pa transition,
///   passes `2 δ² d A Δp / μ` = 2 × 0.04 × 3.568e-4 × 1e-7 × 7 / 0.026 = 0.7685 nL/s.
///
/// Tolerances 0.5 % (the smoothing is 4e-5 at the first drop and 3e-5 at the second).
#[test]
fn a_round_orifice_is_turbulent_under_a_radiator_head_and_laminar_when_tiny() {
    use crate::{COOLANT, HYDRAULIC_OIL, Orifice};
    use kn_units::SquareMeters;
    let flow = |area: f64, fluid, dp: f64| {
        let o = Orifice::new(Node::REFERENCE, Node::REFERENCE, SquareMeters::new(area), fluid);
        let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
        o.eval(&CTX, &[dp, 0.0], &mut flows, &mut jac);
        assert!(jac[0] > 0.0, "slope {}", jac[0]);
        flows[0]
    };
    let head = 1040.0 * 9.81 * 0.16;
    let turbulent = 0.61 * 50e-6 * libm::sqrt(2.0 * head / 1040.0);
    let q = flow(50e-6, COOLANT, head);
    assert!(close(q, turbulent, 5e-3), "radiator hole {q} against {turbulent}");
    let d = libm::sqrt(4.0 * 1e-7 / core::f64::consts::PI);
    let laminar = 2.0 * 0.04 * d * 1e-7 * 7.0 / 0.026;
    let q = flow(1e-7, HYDRAULIC_OIL, 7.0);
    assert!(close(q, laminar, 5e-3), "pin hole {q} against {laminar}");
}
