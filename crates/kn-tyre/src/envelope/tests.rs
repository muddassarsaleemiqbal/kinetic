//! The cams, the effective road, and TY-07's kerb (`tyres.md` §7).

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use kn_units::Meters;

use super::{Cam, RoadEdge, TandemCam, layout};

/// The highest `road − shape` by brute force over a dense sweep of the profile.
fn brute(cam: &Cam, centre: f64, points: &[(f64, f64)]) -> f64 {
    let mut best = f64::NEG_INFINITY;
    for w in points.windows(2) {
        let ((x0, z0), (x1, z1)) = (w[0], w[1]);
        for k in 0..=20_000 {
            let x = x0 + (x1 - x0) * f64::from(k) / 20_000.0;
            if (x - centre).abs() <= cam.length {
                let z = if x1 > x0 { z0 + (z1 - z0) * (x - x0) / (x1 - x0) } else { z0.max(z1) };
                best = best.max(z - cam.shape(x - centre));
            }
        }
    }
    best
}

#[test]
fn the_cam_rides_the_profile_as_a_brute_force_sweep() {
    let cam = Cam::of(Meters::new(0.3135));
    // Its contour's slope inverts in closed form.
    for s in [-3.0, -0.4, -0.01, 0.02, 0.5, 4.0] {
        let u = cam.foot(s);
        let d = (cam.shape(u + 1e-7) - cam.shape(u - 1e-7)) / 2e-7;
        assert!((d - s).abs() < 1e-5 * s.abs().max(1.0), "{s}: {d}");
    }
    let step = [(-1.0, 0.0), (0.0, 0.0), (0.0, 0.1), (1.0, 0.1)];
    let bumpy = [(-0.6, 0.01), (-0.2, -0.02), (0.05, 0.04), (0.05, 0.09), (0.3, 0.07), (0.6, 0.12)];
    for centre in [-0.5, -0.2, -0.05, 0.0, 0.1, 0.3] {
        for points in [&step[..], &bumpy[..]] {
            let fast = cam.lift(centre, points).unwrap();
            let slow = brute(&cam, centre, points);
            assert!((fast - slow).abs() < 1e-6, "{centre}: {fast} against {slow}");
            assert!(fast >= slow - 1e-12);
        }
    }
    // Over a step ahead, the closed form: H − z(x_s − x_c).
    let lift = cam.lift(-0.2, &step).unwrap();
    assert!((lift - (0.1 - cam.shape(0.2)).max(0.0)).abs() < 1e-12);
}

#[test]
fn an_inclined_plane_gives_its_slope_and_cross_slope() {
    let tandem = TandemCam::of(Meters::new(0.3135), Meters::new(0.07));
    for wide in [false, true] {
        let (offsets, count) = layout(Meters::new(tandem.reach()), Meters::new(0.17), wide);
        let (s, c) = (0.08, -0.05);
        let heights = offsets.map(|(x, y)| Meters::new(0.02 + s * x.value() + c * y.value()));
        let road = tandem.effective(&offsets, &heights, count, &[]).unwrap();
        println!("plane: height {:.5} m, slope {:.6}, cross {:.6}", road.height.value(), road.slope, road.cross);
        assert!((road.slope - s).abs() < 1e-12 && (road.cross - c).abs() < 1e-12);
        // On the flat it is the ground itself.
        let flat = tandem.effective(&offsets, &[Meters::new(0.02); 16], count, &[]).unwrap();
        assert!((flat.height.value() - 0.02).abs() < 1e-15 && flat.slope == 0.0 && flat.cross == 0.0);
    }
    // A step under one shoulder (an edge along the direction of travel) tilts the road across.
    let (offsets, count) = layout(Meters::new(tandem.reach()), Meters::new(0.17), false);
    let side = RoadEdge { point: [0.0, 0.0], normal: [0.0, 1.0], rise: Meters::new(0.03) };
    let road = tandem.effective(&offsets, &[Meters::new(0.0); 16], count, &[side]).unwrap();
    assert!(road.cross > 0.0 && road.slope.abs() < 1e-12);
}

/// A quarter car crossing a 10 cm kerb at 15 km/h, its hub driven forward: the peak tyre load and longitudinal force,
/// and the largest change of load in a 240 Hz step. `road(x_hub)` gives `(height, slope)`.
fn kerb(step: f64, road: impl Fn(f64) -> (f64, f64)) -> (f64, f64, f64) {
    let (r0, kz, ct) = (0.3135, 210e3, 100.0);
    let (mu, ms, ks, cs, g) = (40.0, 350.0, 25e3, 2500.0, 9.806_65);
    let v = 15.0 / 3.6;
    let (mut zu, mut zs) = (r0 - (mu + ms) * g / kz, 0.0);
    zs += zu + 0.3 - ms * g / ks;
    let (mut vu, mut vs) = (0.0, 0.0);
    let mut x = -0.8;
    let deflect = |x: f64, zu: f64| {
        let (w, s) = road(x);
        (r0 - (zu - w) / libm::sqrt(1.0 + s * s), s)
    };
    let mut last = deflect(x, zu).0;
    let (mut peak, mut push, mut jump, mut prev) = (0.0_f64, 0.0_f64, 0.0_f64, None::<f64>);
    let mut since = 0.0;
    let n = (1.2 / v / step) as usize;
    for _ in 0..n {
        let (d, s) = deflect(x, zu);
        let fn_ = (kz * d + ct * (d - last) / step).max(0.0) * f64::from(u8::from(d > 0.0));
        last = d;
        let cos = 1.0 / libm::sqrt(1.0 + s * s);
        let (fz, fx) = (fn_ * cos, -fn_ * s * cos);
        let spring = ks * (zs - zu - 0.3) + cs * (vs - vu);
        vu += step * ((fz + spring) / mu - g);
        vs += step * (-spring / ms - g);
        zu += step * vu;
        zs += step * vs;
        x += step * v;
        peak = peak.max(fz);
        push = push.min(fx);
        since += step;
        if since >= 1.0 / 240.0 - 1e-12 {
            if let Some(p) = prev {
                jump = jump.max((fz - p).abs());
            }
            prev = Some(fz);
            since = 0.0;
        }
    }
    (peak, push, jump)
}

#[test]
fn a_10_cm_kerb_at_15_km_h_against_the_tandem_cams() {
    // TY-07 (Pacejka 2012 §10.1.3; Schmeitz 2004): the kerb from a road edge, not terrain cells; the peak vertical load
    // within 15 % of the tandem-cam reference, a smooth pulse, and no single-ray spike.
    let tandem = TandemCam::of(Meters::new(0.3135), Meters::new(0.07));
    // The reference: the same cams over the exact step profile, integrated at 100 kHz.
    let exact = |x: f64| {
        let pts = [(-x - 2.0, 0.0), (-x, 0.0), (-x, 0.1), (-x + 2.0, 0.1)];
        tandem.row(&pts).unwrap()
    };
    // The tyre: its 3 × 3 samples of flat terrain and the kerb as an edge, at 240 Hz.
    let (offsets, count) = layout(Meters::new(tandem.reach()), Meters::new(0.17), false);
    let flat = [Meters::new(0.0); 16];
    let sampled = |x: f64| {
        let edge = RoadEdge { point: [-x, 0.0], normal: [1.0, 0.0], rise: Meters::new(0.1) };
        let r = tandem.effective(&offsets, &flat, count, &[edge]).unwrap();
        (r.height.value(), r.slope)
    };
    let ray = |x: f64| (if x >= 0.0 { 0.1 } else { 0.0 }, 0.0);
    let (ref_peak, ref_push, ref_jump) = kerb(1e-5, exact);
    let (peak, push, jump) = kerb(1.0 / 240.0, sampled);
    let (ray_peak, _, ray_jump) = kerb(1.0 / 240.0, ray);
    println!(
        "kerb: reference {:.2} kN (F_x {:.2} kN, step {:.2} kN); tyre {:.2} kN ({:+.1} %; F_x {:.2} kN, step {:.2} kN); single ray {:.2} kN (step {:.2} kN)",
        ref_peak * 1e-3,
        ref_push * 1e-3,
        ref_jump * 1e-3,
        peak * 1e-3,
        (peak - ref_peak) / ref_peak * 100.0,
        push * 1e-3,
        jump * 1e-3,
        ray_peak * 1e-3,
        ray_jump * 1e-3
    );
    assert!((peak - ref_peak).abs() <= 0.15 * ref_peak);
    assert!(push < 0.0);
    // No spike: the single ray's peak and its largest step change both stand well above the cams'.
    assert!(ray_peak > 1.2 * peak && ray_jump > 2.0 * jump);
}
