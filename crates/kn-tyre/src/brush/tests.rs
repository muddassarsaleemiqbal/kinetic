use kn_units::{Meters, Newtons};

use super::{Brush, Savkoor, Slip};
use crate::reference::{bakker_c_alpha, bakker_fx, bakker_fy, bakker_mu_y, bakker_trail, simpson};

fn brush(c: [f64; 2], mu: [f64; 2], a: f64) -> Brush {
    Brush {
        slip_stiffness: Newtons::new(c[0]),
        cornering_stiffness: Newtons::new(c[1]),
        friction: mu,
        half_length: Meters::new(a),
    }
}

/// The brush integrated bristle by bristle: each bristle at `x` carries `c_p (a − x) σ` while that stress,
/// normalised by each axis's friction, stays under the parabolic pressure, and slides at `ratio μ_i q_z ψ̂_i` behind.
/// The breakaway point is found by bisection on that test, each zone by Simpson's rule: nothing of the closed form.
fn integrated(b: &Brush, s: Slip, fz: f64, ratio: f64) -> ([f64; 2], f64) {
    let a = b.half_length.value();
    let [mx, my] = b.friction;
    let cp = [b.slip_stiffness.value() / (2.0 * a * a), b.cornering_stiffness.value() / (2.0 * a * a)];
    let q = |x: f64| 3.0 * fz / (4.0 * a) * (1.0 - x * x / (a * a));
    let stick = |x: f64| [cp[0] * (a - x) * s.x, cp[1] * (a - x) * s.y];
    let excess = |x: f64| {
        let t = stick(x);
        libm::hypot(t[0] / mx, t[1] / my) - q(x)
    };
    // Sticking at the leading edge, sliding (or at the limit) at the trailing edge.
    let (mut lo, mut hi) = (-a, a * (1.0 - 1e-12));
    if excess(lo) <= 0.0 {
        lo = -a;
        hi = -a;
    } else if excess(hi) > 0.0 {
        lo = a;
        hi = a;
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if excess(mid) > 0.0 { lo = mid } else { hi = mid }
    }
    let xt = 0.5 * (lo + hi);
    let t = stick(0.0);
    let n = libm::hypot(t[0] / mx, t[1] / my);
    let dir = if n > 0.0 { [t[0] / mx / n, t[1] / my / n] } else { [0.0; 2] };
    let slide = |x: f64, i: usize| ratio * [mx, my][i] * q(x) * dir[i];
    let n_steps = 4000;
    let mut f = [0.0; 2];
    for (i, fi) in f.iter_mut().enumerate() {
        *fi = simpson(|x| stick(x)[i], xt, a, n_steps) + simpson(|x| slide(x, i), -a, xt, n_steps);
    }
    let m = simpson(|x| x * stick(x)[1], xt, a, n_steps) + simpson(|x| x * slide(x, 1), -a, xt, n_steps);
    (f, m)
}

#[test]
fn the_isotropic_brush_is_pacejkas_closed_form() {
    // Pacejka 2012, eq. 3.11 and 3.39, with ψ the normalised slip: F = μ F_z (3ψ − 3ψ² + ψ³), M = −μ F_z a ψ_y (1 − ψ)³.
    let (mu, fz, a) = (0.95, 4000.0, 0.075);
    let b = brush([90e3, 60e3], [mu, mu], a);
    let load = Newtons::new(fz);
    for i in 0..=40 {
        for j in 0..=8 {
            let psi = 1.2 * f64::from(i) / 40.0;
            let th = core::f64::consts::FRAC_PI_2 * f64::from(j) / 8.0;
            let (px, py) = (psi * libm::cos(th), psi * libm::sin(th));
            let s = Slip { x: px * 3.0 * mu * fz / 90e3, y: py * 3.0 * mu * fz / 60e3 };
            let f = b.force(s, load, 1.0);
            let p = psi.min(1.0);
            let mag = mu * fz * (3.0 * p - 3.0 * p * p + p * p * p);
            let total = libm::hypot(f.force[0].value(), f.force[1].value());
            assert!((total - mag).abs() < 1e-9 * fz, "ψ {psi}: {total} against {mag}");
            let m = if psi < 1.0 { -mu * fz * a * py * (1.0 - psi).powi(3) } else { 0.0 };
            assert!((f.aligning.value() - m).abs() < 1e-11 * fz * a, "ψ {psi}: {} against {m}", f.aligning.value());
        }
    }
}

#[test]
fn ty_01_the_closed_form_is_the_brush_integrated_bristle_by_bristle() {
    // Anisotropic, with sliding friction below the static: within 1e-6 of the load (TY-01's analytical gate).
    let (fz, a) = (5000.0, 0.08);
    let b = brush([110e3, 70e3], [1.05, 0.93], a);
    for &ratio in &[1.0, 0.72] {
        for &(sx, sy) in &[(0.01, 0.0), (0.0, 0.02), (-0.03, 0.05), (0.08, -0.04), (-0.2, 0.3), (0.004, 0.009)] {
            let s = Slip { x: sx, y: sy };
            let closed = b.force(s, Newtons::new(fz), ratio);
            let (f, m) = integrated(&b, s, fz, ratio);
            for (c, f) in closed.force.iter().zip(f) {
                assert!((c.value() - f).abs() < 1e-6 * fz, "σ ({sx}, {sy}) at {ratio}: {c} against {f}");
            }
            let err = (closed.aligning.value() - m).abs();
            assert!(err < 1e-6 * fz * a, "σ ({sx}, {sy}) at {ratio}: M {} against {m}", closed.aligning.value());
        }
    }
}

#[test]
fn ty_01a_pure_sliding_saturates_at_each_axis_friction() {
    let fz = 4000.0;
    let b = brush([80e3, 60e3], [1.0, 0.93], 0.07);
    let across = b.force(Slip { x: 0.0, y: 5.0 }, Newtons::new(fz), 1.0);
    assert!((across.force[1].value() - 0.93 * fz).abs() < 1e-9 * fz);
    let along = b.force(Slip { x: -5.0, y: 0.0 }, Newtons::new(fz), 1.0);
    assert!((along.force[0].value() + fz).abs() < 1e-9 * fz);
    // The identity per axis below saturation: F_y = μ_y F_z (3ψ − 3ψ² + ψ³) at pure lateral slip.
    let psi: f64 = 0.4;
    let f = b.force(Slip { x: 0.0, y: psi * 3.0 * 0.93 * fz / 60e3 }, Newtons::new(fz), 1.0);
    let hand = 0.93 * fz * (3.0 * psi - 3.0 * psi * psi + psi.powi(3));
    assert!((f.force[1].value() - hand).abs() < 1e-9 * fz);
}

#[test]
fn the_initial_trail_is_a_third_of_the_half_length() {
    let a = 0.075;
    let b = brush([90e3, 60e3], [1.0, 0.95], a);
    let f = b.force(Slip { x: 0.0, y: 1e-7 }, Newtons::new(4000.0), 1.0);
    let trail = -f.aligning.value() / f.force[1].value();
    assert!((trail / (a / 3.0) - 1.0).abs() < 1e-5, "{trail}");
}

#[test]
fn the_inverse_returns_the_slip_and_its_slope_is_the_derivative() {
    let (fz, load) = (4500.0, Newtons::new(4500.0));
    let b = brush([100e3, 65e3], [1.02, 0.94], 0.08);
    for &(sx, sy) in &[(1e-6, 0.0), (0.0, 1e-9), (0.01, 0.02), (-0.05, 0.03), (0.02, -0.11), (0.001, 0.0005)] {
        let s = Slip { x: sx, y: sy };
        let f = b.force(s, load, 1.0).force;
        let back = b.slip_for(f, load);
        assert!((back.x - sx).abs() < 1e-8 * (1.0 + sx.abs()) && (back.y - sy).abs() < 1e-8 * (1.0 + sy.abs()));
        let slope = b.slip_slope(f, load);
        let h = 1e-4 * f[0].value().abs().max(f[1].value().abs()) + 1e-9 * fz;
        for j in 0..2 {
            let mut up = f;
            let mut dn = f;
            up[j] += Newtons::new(h);
            dn[j] -= Newtons::new(h);
            let (su, sd) = (b.slip_for(up, load), b.slip_for(dn, load));
            let d = [(su.x - sd.x) / (2.0 * h), (su.y - sd.y) / (2.0 * h)];
            for i in 0..2 {
                let scale = slope[i][i].abs();
                assert!((slope[i][j] - d[i]).abs() < 1e-4 * scale, "({sx}, {sy}) [{i}][{j}]: {} {}", slope[i][j], d[i]);
            }
        }
    }
    let at_rest = b.slip_slope([Newtons::new(0.0); 2], load);
    assert!((at_rest[0][0] - 1.0 / 100e3).abs() < 1e-15 && (at_rest[1][1] - 1.0 / 65e3).abs() < 1e-15);
}

/// The secant times the force is the slip the force needs, per axis, wherever the force has a part on that axis (to
/// 1e-8), and at no force it is `1 / C_i` (Pacejka's linear range, `F = C σ`).
#[test]
fn the_secant_times_the_force_is_the_slip() {
    let load = Newtons::new(4500.0);
    let b = brush([100e3, 65e3], [1.02, 0.94], 0.08);
    for &(sx, sy) in &[(1e-6, 1e-7), (0.01, 0.02), (-0.05, 0.03), (0.02, -0.11), (0.001, 0.0005)] {
        let s = Slip { x: sx, y: sy };
        let f = b.force(s, load, 1.0).force;
        let secant = b.secant(f, load);
        for (i, want) in [sx, sy].into_iter().enumerate() {
            let got = secant[i] * f[i].value();
            assert!((got - want).abs() < 1e-8 * (1.0 + want.abs()), "({sx}, {sy}) axis {i}: {got} against {want}");
        }
    }
    let at_rest = b.secant([Newtons::new(0.0); 2], load);
    assert!((at_rest[0] - 1.0 / 100e3).abs() < 1e-15 && (at_rest[1] - 1.0 / 65e3).abs() < 1e-15);
}

#[test]
fn savkoor_falls_from_one_to_its_residual() {
    let s = Savkoor::DRY;
    assert!((s.ratio(kn_units::MetersPerSecond::new(0.0)) - 1.0).abs() < 1e-15);
    let at_vm = s.ratio(kn_units::MetersPerSecond::new(3.0));
    let r = s.residual;
    assert!((at_vm - (r + (1.0 - r) * libm::exp(-1.0))).abs() < 1e-15);
    assert!((s.ratio(kn_units::MetersPerSecond::new(1e4)) - r).abs() < 1e-9);
}

/// The dry law against its source: a tyre locked at 40 km/h on dry asphalt, "about 680 lbs." of a 910 lb peak (NHTSA,
/// DOT HS 809 747, 2005, Fig. 4.2 and 4.7), read to the figure's precision.
#[test]
fn the_dry_law_locked_at_forty_gives_nhtsas_three_quarters_of_the_peak() {
    let locked = Savkoor::DRY.ratio(kn_units::MetersPerSecond::new(40.0 / 3.6));
    assert!((locked - 680.0 / 910.0).abs() < 0.005, "{locked}");
}

/// TY-01 against the Bakker 1987 Magic Formula at 2, 4 and 6 kN: the brush given the reference's cornering stiffness
/// and peak friction at each load. TY-01 gates peak and stiffness at 8 %; given both, the brush's lateral curve over
/// 0–12° is gated by its RMS error, within 8 % of the peak (the pre-validation measured 2.2, 3.8 and 6.4 %). Its
/// shape differs most near 4° at 4 kN (the parabolic brush's knee is softer than the reference's, `tyres.md` §2.3),
/// printed. The trail `a / 3`, the half-length from the 205/55R16's deflection under Rhyne's 211 kN/m at 2.2 bar, is
/// gated within 8 % at the nominal 4 kN; it runs long at light load and short at heavy (`tyres.md` §2.3), printed.
#[test]
fn ty_01_the_brush_against_bakker_1987() {
    let (r0, kz) = (0.316, 211.1e3);
    for &fz in &[2.0, 4.0, 6.0] {
        let load = Newtons::new(fz * 1000.0);
        let d = fz * 1000.0 / kz;
        let a = libm::sqrt(r0 * d - d * d);
        let (ca, mu) = (bakker_c_alpha(fz), bakker_mu_y(fz));
        let b = brush([ca, ca], [mu, mu], a);
        let fy = |deg: f64| b.force(Slip { x: 0.0, y: libm::tan(deg.to_radians()) }, load, 1.0).force[1].value();
        let n = 120;
        let sq: f64 = (1..=n).map(|i| f64::from(i) * 0.1).map(|deg| (fy(deg) - bakker_fy(fz, deg)).powi(2)).sum();
        let rms = libm::sqrt(sq / f64::from(n)) / (mu * fz * 1000.0);
        let peak = |f: &dyn Fn(f64) -> f64| {
            (1..300)
                .map(|i| f64::from(i) * 0.1)
                .map(|d| (d, f(d)))
                .fold((0.0, 0.0), |m, p| if p.1 > m.1 { p } else { m })
        };
        let (pb, pr) = (peak(&fy), peak(&|d| bakker_fy(fz, d)));
        println!(
            "TY-01 {fz} kN: RMS {:.1} % of peak; 4° {:+.1} %, 8° {:+.1} %; peak {:.1}° against {:.1}°",
            100.0 * rms,
            100.0 * (fy(4.0) / bakker_fy(fz, 4.0) - 1.0),
            100.0 * (fy(8.0) / bakker_fy(fz, 8.0) - 1.0),
            pb.0,
            pr.0
        );
        assert!(rms <= 0.08);
        assert!((pb.1 / pr.1 - 1.0).abs() <= 0.08);
        let trail = a / 3.0;
        println!("TY-01 {fz} kN: trail a/3 {:.1} mm, Bakker {:.1} mm", 1e3 * trail, 1e3 * bakker_trail(fz));
        if (fz - 4.0).abs() < 1e-9 {
            assert!((trail / bakker_trail(fz) - 1.0).abs() <= 0.08);
        }
    }
}

/// TY-01's longitudinal half: the brush given Bakker's slip stiffness and peak friction at 4 kN, the sliding friction
/// at the static, peaks at a slip within 8 % of the reference's peak slip.
#[test]
fn ty_01_longitudinal_peak_slip_against_bakker_1987() {
    let fz = 4.0;
    let load = Newtons::new(fz * 1000.0);
    let ck = (49.6 * fz * fz + 226.0 * fz) * libm::exp(-0.069 * fz) * 100.0;
    let mu = (-21.3 * fz * fz + 1144.0 * fz) / (1000.0 * fz);
    let b = brush([ck, ck], [mu, mu], 0.075);
    let peak = |f: &dyn Fn(f64) -> f64| {
        (1..4000).map(|i| f64::from(i) * 1e-4).map(|k| (k, f(k))).fold((0.0, 0.0), |m, p| if p.1 > m.1 { p } else { m })
    };
    let (k_ref, f_ref) = peak(&|k| bakker_fx(fz, 100.0 * k));
    let (k_brush, f_brush) = peak(&|k| b.force(Slip::from_practical(k, 0.0), load, 1.0).force[0].value());
    println!("TY-01 Fx at 4 kN: brush {f_brush:.0} N at κ {k_brush:.4}; Bakker {f_ref:.0} N at κ {k_ref:.4}");
    assert!((f_brush / f_ref - 1.0).abs() <= 0.08);
    assert!((k_brush / k_ref - 1.0).abs() <= 0.08);
}
