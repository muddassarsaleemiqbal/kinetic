//! A part's ports coupled through its nodes (`kn-net-core`, `network/group.rs`): a pump feeding a cylinder through
//! a valve. The group's `Jᵀ Z J` must be the part's port matrix `C_ij = −∂effortᵢ/∂rateⱼ`, read here by moving each
//! port in turn on a circuit of its own and solving again: its diagonal each port's own line, its off-diagonal the
//! geometric mean of `C_ij` and `C_ji` (they differ by the pump's efficiency, `η_hm` = 0.9).

use kn_units::{Meters, MetersPerSecond, Radians, RadiansPerSecond};

use super::hydraulic::{Circuit, DT, circuit};
use kn_net_core::{PortDrive, PortMotion};

/// The circuit with its valve thrown to A, its pump at `omega` and its rod at `v`, solved: its pump's torque and its
/// cylinder's force, and their lines' damping.
fn solved(omega: f64, v: f64) -> (Circuit, [f64; 2], [f64; 2]) {
    let mut c = circuit();
    c.net.get_mut(c.valve).unwrap().command = 1.0;
    c.net.set_motion(c.pump, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(omega) });
    c.net.set_motion(c.cylinder, PortMotion::Sliding { travel: Meters::new(0.1), rate: MetersPerSecond::new(v) });
    c.net.find_port_groups(true);
    c.net.solve(DT).unwrap();
    let Some(PortDrive::Torque { torque, damping: dp }) = c.net.drive(c.pump) else { panic!("a pump loads a shaft") };
    let Some(PortDrive::Force { force, damping: dc }) = c.net.drive(c.cylinder) else { panic!("a cylinder drives") };
    // The drive lines' efforts are at zero rate: at the rates solved at, `effort − damping × rate`.
    let efforts = [torque.value() - dp.value() * omega, force.value() - dc.value() * v];
    (c, efforts, [dp.value(), dc.value()])
}

/// The pump at 1,500 rpm (`SPEED`) delivering 15 L/min, the rod extending at 0.1 m/s (11.8 L/min) and the relief
/// passing the rest, at 150 bar: the group holds both ports, and its `Jᵀ Z J` is the port matrix to 1 % (the finite
/// differences' own error is of order their step's share of the relief's curve).
#[test]
fn a_pump_and_the_cylinder_it_feeds_are_one_group_whose_matrix_is_their_port_matrix() {
    let omega = 50.0 * core::f64::consts::PI;
    let v = 0.125;
    let (c, efforts, damping) = solved(omega, v);
    let groups = c.net.port_groups();
    assert_eq!(groups.len(), 1, "one part, one group: {groups:?}");
    let g = &groups[0];
    let place = |element: usize| g.ports.iter().position(|p| p.0 == element).unwrap();
    let (pump, cylinder) = (place(c.pump.index()), place(c.cylinder.index()));
    let n = g.rows.len();
    let coefficient = |t: usize, i: usize| g.rows[t].iter().find(|x| x.0 == i).map_or(0.0, |x| x.1);
    let s = |i: usize, j: usize| -> f64 {
        (0..n)
            .map(|t| (0..n).map(|u| coefficient(t, i) * g.impedance[t * n + u] * coefficient(u, j)).sum::<f64>())
            .sum()
    };
    // The port matrix by finite differences: each rate moved by a thousandth, the other held.
    let [dw, dv] = [omega * 1e-3, v * 1e-3];
    let (_, by_pump, _) = solved(omega + dw, v);
    let (_, by_rod, _) = solved(omega, v + dv);
    let c_pp = -(by_pump[0] - efforts[0]) / dw;
    let c_cp = -(by_pump[1] - efforts[1]) / dw;
    let c_pc = -(by_rod[0] - efforts[0]) / dv;
    let c_cc = -(by_rod[1] - efforts[1]) / dv;
    let close = |got: f64, want: f64| (got - want).abs() <= 0.01 * want.abs();
    assert!(close(s(pump, pump), damping[0]), "pump: {} against its line's {}", s(pump, pump), damping[0]);
    assert!(
        close(s(cylinder, cylinder), damping[1]),
        "rod: {} against its line's {}",
        s(cylinder, cylinder),
        damping[1]
    );
    assert!(close(damping[0], c_pp) && close(damping[1], c_cc), "lines {damping:?} against {c_pp}, {c_cc}");
    let mean = (c_pc * c_cp).sqrt() * c_pc.signum();
    assert!(close(s(pump, cylinder), mean), "cross {} against C_pc {c_pc}, C_cp {c_cp}", s(pump, cylinder));
    assert!(close(s(cylinder, pump), mean), "cross {} against C_pc {c_pc}, C_cp {c_cp}", s(cylinder, pump));
}
