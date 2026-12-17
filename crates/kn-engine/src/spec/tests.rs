use core::f64::consts::PI;

use kn_units::{Meters, RadiansPerSecond};

use super::{Cycle, Geometry, Layout, SpecError, cylinders};

fn deg(x: f64) -> f64 {
    x.to_degrees()
}

#[test]
fn the_slider_crank_holds_its_volumes() {
    // MECH-05's 4.5 L four: 108 × 123 mm, 17.0:1, a 200 mm rod.
    let g =
        Geometry::new(Meters::new(0.108), Meters::new(0.123), Meters::new(0.200), 17.0, 4, Cycle::FourStroke).unwrap();
    assert!((g.displacement().value() - 4.507e-3).abs() < 1e-5, "{}", g.displacement().value());
    assert!((g.volume(0.0) - g.clearance()).abs() < 1e-15);
    assert!((g.volume(PI) - g.clearance() - g.swept()).abs() < 1e-12);
    // dV/dθ is the derivative of V(θ).
    for i in 0..36 {
        let t = 0.1 + 0.17 * f64::from(i);
        let h = 1e-6;
        let fd = (g.volume(t + h) - g.volume(t - h)) / (2.0 * h);
        assert!((fd - g.volume_rate(t)).abs() < 1e-9 * g.swept(), "θ {t}");
    }
    // Mean piston speed at 2,200 rpm: 2 S n = 9.02 m/s.
    let w = RadiansPerSecond::new(2200.0 * PI / 30.0);
    assert!((g.piston_speed(w).value() - 9.02).abs() < 0.01);
}

#[test]
fn limits_are_refused_with_their_names() {
    let m = Meters::new;
    let four = Cycle::FourStroke;
    assert_eq!(Geometry::new(m(0.02), m(0.02), m(0.05), 10.0, 12, four), Err(SpecError::Bore));
    assert_eq!(Geometry::new(m(0.1), m(0.16), m(0.3), 10.0, 4, four), Err(SpecError::Stroke));
    assert_eq!(Geometry::new(m(0.1), m(0.1), m(0.2), 25.0, 4, four), Err(SpecError::CompressionRatio));
    assert_eq!(Geometry::new(m(0.1), m(0.1), m(0.2), 10.0, 17, four), Err(SpecError::Cylinders));
}

#[test]
fn firing_phases_follow_the_standard_orders() {
    let four = Cycle::FourStroke;
    // Inline four 1-3-4-2: cylinders fire at 0, 540, 180, 360 and throws are 0, 180, 180, 0.
    let i4 = cylinders(Layout::Inline, 4, four).unwrap();
    let fires: Vec<f64> = i4.iter().map(|c| deg(c.fire).round()).collect();
    assert_eq!(fires, [0.0, 540.0, 180.0, 360.0]);
    let throws: Vec<f64> = i4.iter().map(|c| deg(c.throw).round() % 360.0).collect();
    assert_eq!(throws, [0.0, 180.0, 180.0, 0.0]);
    // Every layout with a standard order fires evenly, and the vees' cylinder pairs share their throws.
    for (layout, n) in [(Layout::Inline, 6), (Layout::Vee(PI / 2.0), 8), (Layout::Vee(PI / 3.0), 12)] {
        let c = cylinders(layout, n, four).unwrap();
        let mut f: Vec<f64> = c.iter().map(|c| deg(c.fire)).collect();
        f.sort_by(f64::total_cmp);
        let step = 720.0 / f64::from(u32::try_from(n).unwrap());
        for (j, x) in f.iter().enumerate() {
            assert!((x - step * f64::from(u32::try_from(j).unwrap())).abs() < 1e-9, "{layout:?} {n}: {f:?}");
        }
        if let Layout::Vee(_) = layout {
            for k in 0..n / 2 {
                let (a, b) = (c[k].throw, c[k + n / 2].throw);
                let d = (a - b).rem_euclid(2.0 * PI);
                assert!(d < 1e-9 || (2.0 * PI - d) < 1e-9, "{n}: pair {k} throws {} {}", deg(a), deg(b));
            }
        }
    }
    // A 45° V-twin fires odd: the second 360° − 45° = 315° after the first.
    let twin = cylinders(Layout::Vee(PI / 4.0), 2, four).unwrap();
    assert!((deg(twin[1].fire) - 315.0).abs() < 1e-9);
    assert!((twin[0].throw - twin[1].throw).abs() < 1e-9);
}
