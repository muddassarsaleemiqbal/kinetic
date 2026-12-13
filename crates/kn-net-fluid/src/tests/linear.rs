//! The linearly implicit step (`Settings::linear`): one linear solve a part a step from the last committed
//! potentials, with each store moved by its linearised flow (a Rosenbrock-W step of order one in flux form;
//! Steihaug and Wolfbrandt, *Math. Comp.* 33, 1979). Its fixed point is backward Euler's, so a steady circuit
//! lands on the same operating point; and the flows it moves balance at every node, so no oil is made or lost.

use super::close;
use super::hydraulic::{DT, circuit_with, step};
use kn_net_core::{PortDrive, Settings};

fn linear() -> Settings {
    Settings { linear: true, ..Settings::default() }
}

/// The hand figures of `a_cylinder_extends_at_q_over_a_and_the_relief_holds_at_the_stop`, by the linear step:
/// 0.1267 m/s extending against 10 kN (2 %), 157.5 bar and 15 L/min at the relief once at the stop (1 %, 4 %).
#[test]
fn the_linear_step_lands_on_the_hand_figures() {
    let mut c = circuit_with(linear());
    c.net.get_mut(c.valve).unwrap().command = 1.0;
    let mut state = (0.0, 0.0);
    for _ in 0..360 {
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
    assert!(close(state.0, 0.126_66, 0.02), "extending at {} m/s", state.0);
    while state.1 < 0.5 {
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
    for _ in 0..480 {
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
    let rise = c.net.get(c.pump).unwrap().rise().to_bar();
    assert!(close(rise, 157.5, 0.01), "pump at {rise} bar");
    let relieved = c.net.get(c.relief).unwrap().flow().to_liters_per_minute();
    assert!(close(relieved, 15.0, 0.04), "relief passes {relieved} L/min");
    c.net.solve(DT).unwrap();
    assert!(matches!(c.net.drive(c.cylinder), Some(PortDrive::Force { .. })));
    c.net.commit();
}

/// The oil in the tank, the hoses and the cylinder, m³ at gauge zero.
fn oil(c: &super::hydraulic::Circuit) -> f64 {
    let hoses: f64 = c.volumes.iter().map(|&h| c.net.get(h).unwrap().squeezed().value()).sum();
    c.net.get(c.tank).unwrap().contents().value() + hoses + c.net.get(c.cylinder).unwrap().oil().value()
}

/// Through the cycle of `flows_are_conserved_at_every_node` (extend to the stop, relieve, retract with the rod end
/// cavitating) the circuit's oil stays what it was within 2e-9 m³ (2 µL of the tank's 50 L). Not to rounding: a
/// chamber's oil moves by its stiffness `V/β` times its pressure's change, and that stiffness is taken at the
/// chamber's volume at the end of the step where the solve took it at the volume the rod was predicted to reach, a
/// product of two small changes (0.7 µL when the rod starts against its load, 0.3 µL when it reverses). Newton's
/// step holds this cycle to 2.3e-11 m³.
#[test]
fn the_linear_step_makes_and_loses_no_oil() {
    let mut c = circuit_with(linear());
    // A cylinder fills its chambers' dead volume at its first commit.
    let mut state = step(&mut c, 200.0, 2_000.0, (0.0, 0.0), 0.5);
    let start = oil(&c);
    for k in 1..1600 {
        c.net.get_mut(c.valve).unwrap().command = if k < 1200 { 1.0 } else { -1.0 };
        state = step(&mut c, 200.0, 2_000.0, state, 0.5);
        let drift = oil(&c) - start;
        assert!(drift.abs() <= 2e-9, "step {k}: {drift:e} m³");
    }
}
