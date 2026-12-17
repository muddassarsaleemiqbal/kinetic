use kn_units::Meters;

use super::stroke::Stroke;

/// Cuts a 1 m lip 0.2 m deep (5,000 units of 40 µm) over a 1 m stroke heading 30° off the grid in `steps` 240 Hz
/// steps; returns the volume cut, m³.
fn stroke(steps: u32) -> f64 {
    let cell = 0.125;
    let (fx, fz) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
    let (rx, rz) = (-fz, fx);
    let step = 1.0 / f64::from(steps);
    let mut s = Stroke::new(Meters::new(cell));
    let lip = |t: f64| {
        let (cx, cz) = (0.3 + fx * t, 0.3 + fz * t);
        [
            [Meters::new(cx - 0.5 * rx), Meters::new(cz - 0.5 * rz)],
            [Meters::new(cx + 0.5 * rx), Meters::new(cz + 0.5 * rz)],
        ]
    };
    let mut units = 0i64;
    for k in 0..steps {
        let (a, b) = (f64::from(k) * step, f64::from(k + 1) * step);
        for (_, n) in s.sweep(lip(a), lip(b), |_| 5_000) {
            units += n;
        }
    }
    f64::from(i32::try_from(units).unwrap()) * 40e-6 * cell * cell
}

#[test]
fn a_stroke_cuts_its_swept_volume_at_any_speed() {
    // terrain.md §8 test 15: within 1 % of w · L · d = 0.2 m³, from 2 mm/s to 2 m/s.
    let exact = 1.0 * 1.0 * 0.2;
    // 1 m at 2 mm/s, 2 cm/s, 20 cm/s and 2 m/s, in 240 Hz steps.
    let cuts: Vec<f64> = [120_000, 12_000, 1_200, 120].iter().map(|&n| stroke(n)).collect();
    for c in &cuts {
        assert!((c - exact).abs() < 0.01 * exact, "{c} vs {exact}");
    }
    // And the same whatever the step: whole-unit rounding only.
    let spread = cuts.iter().fold(0.0f64, |m, c| m.max((c - cuts[0]).abs()));
    assert!(spread < 1e-3 * exact, "{cuts:?}");
}
