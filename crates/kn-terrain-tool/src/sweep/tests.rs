use kn_units::Meters;

use super::stroke::{CellIndex, Stroke};

/// Cuts a 1 m lip over a 1 m stroke heading 30° off the grid in `steps` 240 Hz steps, going down evenly from `depths[0]` to
/// `depths[1]` units of 40 µm; returns the volume cut, m³.
fn stroke(steps: u32, depths: [i64; 2]) -> f64 {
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
    let mut ground = std::collections::BTreeMap::<CellIndex, i64>::new();
    for k in 0..steps {
        let (a, b) = (f64::from(k) * step, f64::from(k + 1) * step);
        let deep = depths[0] + (depths[1] - depths[0]) * i64::from(2 * k + 1) / i64::from(2 * steps);
        let cuts = s.sweep(lip(a), lip(b), |c| deep - ground.get(&c).copied().unwrap_or(0));
        for (c, n) in cuts {
            units += n;
            *ground.entry(c).or_insert(0) += n;
        }
    }
    f64::from(i32::try_from(units).unwrap()) * 40e-6 * cell * cell
}

#[test]
fn a_stroke_cuts_its_swept_volume_at_any_speed() {
    // terrain.md §8 test 15: within 1 % of w · L · d = 0.2 m³, from 2 mm/s to 2 m/s.
    let exact = 1.0 * 1.0 * 0.2;
    // 1 m at 2 mm/s, 2 cm/s, 20 cm/s and 2 m/s, in 240 Hz steps.
    let cuts: Vec<f64> = [120_000, 12_000, 1_200, 120].iter().map(|&n| stroke(n, [5_000; 2])).collect();
    for c in &cuts {
        assert!((c - exact).abs() < 0.01 * exact, "{c} vs {exact}");
    }
    // And the same whatever the step: whole-unit rounding only.
    let spread = cuts.iter().fold(0.0f64, |m, c| m.max((c - cuts[0]).abs()));
    assert!(spread < 1e-3 * exact, "{cuts:?}");
    // Going down from the surface to 0.4 m on the way: a triangle of the same volume.
    let slanted = stroke(1_200, [0, 10_000]);
    assert!((slanted - exact).abs() < 0.01 * exact, "{slanted} vs {exact}");
}

/// A lip that goes out, comes back and goes out again 0.1 m deeper cuts each pass to its own depth: the ground under it
/// ends at the lower one, where a stroke that remembered its first pass over a cell would cut nothing on the second; and
/// it holds only the cells about its lip.
#[test]
fn a_second_pass_cuts_to_its_own_depth() {
    let m = Meters::new;
    let mut s = Stroke::new(m(0.125));
    let mut ground = std::collections::BTreeMap::<i64, i64>::new();
    let mut pass = |lip: i64, from: f64, to: f64| {
        for k in 0..960 {
            let at = |k: i32| {
                let x = from + (to - from) * f64::from(k) / 960.0;
                [[m(x), m(0.0)], [m(x), m(1.0)]]
            };
            let depth = |c: CellIndex| ground.get(&(c.x * 1000 + c.z)).copied().unwrap_or(0) - lip;
            for (c, n) in s.sweep(at(k), at(k + 1), depth) {
                *ground.entry(c.x * 1000 + c.z).or_insert(0) -= n;
            }
        }
    };
    pass(-2_500, 0.0, 4.0);
    // Raised, and back past where it began.
    pass(100, 4.0, -1.0);
    pass(100, -1.0, 0.0);
    pass(-5_000, 0.0, 4.0);
    assert!(ground.range(0..).count() == 32 * 8 && ground.range(..0).all(|(_, &g)| g == 0));
    assert!(ground.range(0..).map(|(_, g)| g).all(|g| (-5_000..=-4_998).contains(g)), "{ground:?}");
    assert!(s.removed(CellIndex { x: 0, z: 0 }) == 0 && s.removed(CellIndex { x: 31, z: 0 }) >= 2_498);
}
