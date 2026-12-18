//! A pivot turn on flat paving (`tracks.md` §5; TR-03's case on a rigid surface): the sprockets driven at equal and
//! opposite rates, every shoe sliding.
//!
//! The hand calculation is Coulomb's law at each station, the force `−μ N û` against its slip, with the measured load
//! on each station and the measured speed of each belt. The machine turns steadily about a centre `c` at a yaw rate
//! `Ω`: a station at `p` slips at `u = (Ω (p_z − c_z) − b, −Ω (p_x − c_x))` in the frame's axes, `b` its belt's speed.
//! The three unknowns are fixed by the steady turn: the station forces sum to the centripetal force on the machine's
//! centre of mass `g`, `−m Ω² (g − c)`, and to no moment about it (Wong, *Theory of Ground Vehicles*, 4th ed., 2008,
//! §4.6: the centre shifts with the load along the track). They are found by Newton's method.

use kn_math::DVec3;
use kn_units::Radians;

use super::crawler::{FRICTION, MASS, RADIUS, RUN, SPROCKET, TREAD, crawler, stations};
use crate::Plane;

const STEP: f64 = 1.0 / 240.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// The steady turn's residuals at `[Ω, c_x, c_z]`: force along and across less the centripetal force, and the moment
/// about the centre of mass `g`.
fn residual(x: [f64; 3], loads: &[Vec<f64>], belts: &[f64], g: DVec3) -> [f64; 3] {
    let [omega, cx, cz] = x;
    let mut f = [0.0; 3];
    for ((z, load), b) in [TREAD / 2.0, -TREAD / 2.0].into_iter().zip(loads).zip(belts) {
        for (p, n) in stations(z).into_iter().zip(load) {
            let u = [omega * (p.z - cz) - b, -omega * (p.x - cx)];
            let size = libm::hypot(u[0], u[1]);
            let force = [-FRICTION * n * u[0] / size, -FRICTION * n * u[1] / size];
            f[0] += force[0];
            f[1] += force[1];
            f[2] += (p.z - g.z) * force[0] - (p.x - g.x) * force[1];
        }
    }
    let spin = MASS * omega * omega;
    [f[0] + spin * (g.x - cx), f[1] + spin * (g.z - cz), f[2]]
}

/// Newton's method on [`residual`] from `start`, its Jacobian by central differences.
fn steady(start: [f64; 3], loads: &[Vec<f64>], belts: &[f64], g: DVec3) -> [f64; 3] {
    let mut x = start;
    for _ in 0..40 {
        let r = residual(x, loads, belts, g);
        let mut jac = [[0.0; 3]; 3];
        for k in 0..3 {
            let d = 1e-7 * (1.0 + x[k].abs());
            let (mut up, mut down) = (x, x);
            up[k] += d;
            down[k] -= d;
            let (a, b) = (residual(up, loads, belts, g), residual(down, loads, belts, g));
            for i in 0..3 {
                jac[i][k] = (a[i] - b[i]) / (2.0 * d);
            }
        }
        let m = kn_math::DMat3::from_cols_array_2d(&jac).transpose();
        let dx = m.inverse() * DVec3::from_array(r);
        x = [x[0] - dx.x, x[1] - dx.y, x[2] - dx.z];
    }
    x
}

#[test]
fn pivot_turn_on_paving_turns_at_coulombs_yaw_rate() {
    let road = Plane::slope(Radians::new(0.0));
    let mut c = crawler(Radians::new(0.0));
    let rate = 0.5 / RADIUS;
    // The left track (`+z`) forward: its sprocket turns backward about `+z`; the right one the other way.
    c.drive([-rate, rate]);
    for _ in 0..steps(8.0) {
        c.step(&road);
    }
    let n = steps(1.0);
    let mut loads = vec![vec![0.0; 7]; 2];
    let mut belts = [0.0; 2];
    let (mut yaw, mut centre) = (0.0, DVec3::ZERO);
    for _ in 0..n {
        c.step(&road);
        for (k, t) in c.tracks.iter().enumerate() {
            for (i, l) in t.loads().into_iter().enumerate() {
                loads[k][i] += l.value() / f64::from(n);
            }
            belts[k] += t.belt_speed().value() / f64::from(n);
        }
        let pose = c.world.pose(c.frame).unwrap();
        let (v, w) = c.world.velocity(c.frame).unwrap();
        // The turning centre in the frame's axes: where the frame's point stands still, `c = (v_z, ·, −v_x) / Ω`.
        let local = pose.rotation.inverse() * v;
        yaw += w.y / f64::from(n);
        centre += DVec3::new(local.z / w.y, 0.0, -local.x / w.y) / f64::from(n);
    }
    // The machine's centre of mass: the frame's at its middle, the sprockets' at the rear of the run.
    let g = DVec3::new(-RUN / 2.0 * 2.0 * SPROCKET / MASS, 0.0, 0.0);
    let [omega, cx, cz] = steady([belts[0] / (TREAD / 2.0) * 0.8, 0.0, 0.0], &loads, &belts, g);
    eprintln!("yaw {yaw:.5} rad/s against {omega:.5}; centre {:.4} {:.4} against {cx:.4} {cz:.4}", centre.x, centre.z);
    assert!(omega > 0.0 && (yaw - omega).abs() < 5e-3 * omega, "{yaw} against {omega}");
    assert!((centre.x - cx).abs() < 0.01 && (centre.z - cz).abs() < 0.01, "{centre} against {cx} {cz}");
}

/// Driven straight on flat paving at a steady 0.5 m/s, nothing resists the machine, so once the belt has laid two runs
/// of fresh shoes no shoe is sheared: every station's force is nil (under 1 N against its 14 kN load), whatever the
/// start's spin-up left in the shoes.
#[test]
fn a_straight_run_lays_fresh_shoes() {
    let road = Plane::slope(Radians::new(0.0));
    let mut c = crawler(Radians::new(0.0));
    let rate = 0.5 / RADIUS;
    c.drive([-rate, -rate]);
    for _ in 0..steps(2.0 * RUN / 0.5 + 1.0) {
        c.step(&road);
    }
    for t in &c.tracks {
        for f in t.forces() {
            assert!(f[0].value().abs() < 1.0 && f[1].value().abs() < 1.0, "{f:?}");
        }
    }
}
