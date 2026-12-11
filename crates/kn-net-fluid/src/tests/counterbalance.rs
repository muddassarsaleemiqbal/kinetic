//! The counterbalance valve against its hand laws: it holds, opens on its pilot, and passes oil in freely.

use kn_units::{CubicMetersPerSecond, Pascals, RadiansPerSecond, Seconds, SquareMeters};

use super::close;
use crate::{Counterbalance, HYDRAULIC_OIL};
use kn_net_core::{Ctx, Element, Node};

const CTX: Ctx = Ctx { dt: Seconds::new(1.0), omega: RadiansPerSecond::ZERO };

/// Set to 150 bar with a 3:1 pilot ratio, a 1 cm² poppet, its check rated 60 L/min.
fn valve() -> Counterbalance {
    let n = Node::REFERENCE;
    let rated = CubicMetersPerSecond::from_liters_per_minute(60.0);
    Counterbalance::new([n, n, n], Pascals::from_bar(150.0), 3.0, SquareMeters::new(1e-4), rated, HYDRAULIC_OIL)
}

/// The flow out of the load port (into V) at potentials V, L and X, Pa.
fn out_of_load(v: [f64; 3]) -> f64 {
    let (mut flows, mut jac) = ([0.0; 3], [0.0; 9]);
    valve().eval(&CTX, &v, &mut flows, &mut jac);
    flows[1]
}

/// A load at 100 bar with no pilot pressure is held: only the seat's leak, 5e-16 × 1e7 = 5e-9 m³/s (0.3 mL/min),
/// passes. Tolerance: under 1e-8 m³/s.
#[test]
fn a_counterbalance_valve_holds_its_load_without_pilot() {
    let q = out_of_load([0.0, 100e5, 0.0]);
    assert!(q > 0.0 && q < 1e-8, "leak {q} m³/s");
}

/// With 50 bar on its pilot the 100 bar load passes its 150 bar setting by `100 + 3 × 50 − 150` = 100 bar, so the
/// poppet is `100 / (100 + 20)` = 0.8333 open and meters `Cd a √(2 Δp / ρ)` out at 100 bar. Tolerance 0.5 % (the
/// orifice's laminar smoothing and the knee).
#[test]
fn a_counterbalance_valve_opens_on_its_pilot() {
    let rho = HYDRAULIC_OIL.density.value();
    let want = 0.61 * 1e-4 * (100.0 / 120.0) * libm::sqrt(2.0 * 100e5 / rho);
    let got = out_of_load([0.0, 100e5, 50e5]);
    assert!(close(got, want, 5e-3), "metered {got} against {want} m³/s");
    // Below the pilot's threshold (100 + 3 × 15 = 145 bar < 150) it still holds.
    assert!(out_of_load([0.0, 100e5, 15e5]) < 1e-8);
}

/// Oil into the actuator passes the check: 1.5 bar from V to L passes its rated 60 L/min = 1e-3 m³/s, less the
/// knee's 0.1 bar: 0.9e-3 m³/s (the seated poppet's leak adds 7.5e-11). Tolerance 1e-6.
#[test]
fn a_counterbalance_valve_lets_oil_in_through_its_check() {
    let q = -out_of_load([1.5e5, 0.0, 0.0]);
    assert!(close(q, 0.9e-3, 1e-6), "check flow {q} m³/s");
}

/// Its Jacobian is the derivative of its flows (central differences, 1e-6 relative), opening and held.
#[test]
fn a_counterbalance_valves_jacobian_matches_its_flows() {
    let cbv = valve();
    for v in [[2e5, 100e5, 40e5], [10e5, 3e5, 0.0], [0.0, 120e5, 12e5]] {
        let (mut flows, mut jac) = ([0.0; 3], [0.0; 9]);
        cbv.eval(&CTX, &v, &mut flows, &mut jac);
        for col in 0..3 {
            let h = 10.0;
            let (mut up, mut down) = (v, v);
            up[col] += h;
            down[col] -= h;
            let (mut fu, mut fd, mut j) = ([0.0; 3], [0.0; 3], [0.0; 9]);
            cbv.eval(&CTX, &up, &mut fu, &mut j);
            cbv.eval(&CTX, &down, &mut fd, &mut j);
            for row in 0..3 {
                let numeric = (fu[row] - fd[row]) / (2.0 * h);
                let scale = jac.iter().fold(1e-12_f64, |m, x| m.max(x.abs()));
                assert!((jac[row * 3 + col] - numeric).abs() <= 1e-6 * scale, "∂{row}/∂{col} at {v:?}");
            }
        }
    }
}

/// A pressure held at a node through a conductance: a stiff line to the rest of a circuit.
struct Held {
    node: [Node; 1],
    pressure: f64,
    conductance: f64,
}

impl Element<f64> for Held {
    fn terminals(&self) -> &[Node] {
        &self.node
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        flows[0] = self.conductance * (v[0] - self.pressure);
        jac[0] = self.conductance;
    }
}

/// Issue #49: a 20 cc/rev winch motor's port (30 cc of oil) behind its counterbalance valve (210 bar, 3:1), the valve
/// port held near 30 bar and the pilot near 60 bar: the poppet sits at its knee, the check just shut, and the motor
/// turns slowly both ways. Every step must converge. In stress scene A this corner left Newton's method in a
/// two-point cycle (the poppet metering oil in let the node's balance fold) or jumping across the shut band; here
/// 6 of these 3,840 steps did not converge before.
#[test]
fn a_counterbalance_valve_at_its_knees_converges_every_step() {
    use kn_net_core::{Domain, Network, PortMotion};
    use kn_units::{CubicMeters, CubicMetersPerRadian, Radians};
    let mut unconverged = 0;
    for pv in [30.0, 31.0, 31.84, 32.5] {
        for px in [59.0, 59.72, 60.3, 61.0] {
            let oil = HYDRAULIC_OIL;
            let mut net = Network::<f64>::default();
            let mut node = || net.node(Domain::Hydraulic);
            let (v, l, x, a) = (node(), node(), node(), node());
            let held = |node, bar: f64| Held { node: [node], pressure: bar * 1e5, conductance: 2e-9 };
            net.add(held(v, pv));
            let pilot = net.add(held(x, px));
            net.add(held(a, 114.57));
            let rated = CubicMetersPerSecond::from_liters_per_minute(40.0);
            let area = SquareMeters::new(2.5e-5);
            net.add(Counterbalance::new([v, l, x], Pascals::from_bar(210.0), 3.0, area, rated, oil));
            let d = CubicMetersPerRadian::from_cc_per_rev(20.0);
            let motor = net.add(crate::HydraulicMotor::new(a, l, d, 0.92, 0.02, Pascals::from_bar(250.0), 20.0));
            net.add(crate::Volume::new(l, CubicMeters::new(3e-5), oil));
            for k in 0..240_u32 {
                let t = f64::from(k);
                let rate = RadiansPerSecond::new(0.5 * libm::sin(t * 0.05));
                net.set_motion(motor, PortMotion::Turning { angle: Radians::ZERO, rate });
                net.get_mut(pilot).unwrap().pressure = (px + 0.5 * libm::sin(t * 0.13)) * 1e5;
                unconverged += u32::from(!net.solve(Seconds::new(1.0 / 240.0)).unwrap().converged);
                net.commit();
            }
        }
    }
    assert_eq!(unconverged, 0, "unconverged steps");
}
