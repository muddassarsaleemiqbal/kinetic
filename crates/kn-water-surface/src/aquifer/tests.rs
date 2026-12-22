//! The water table against Dupuit's parabola and the first hours of a ditch (Edelman's solution of the linear equation).

use super::{Aquifer, Layer, Over};

/// Sand's conductivity, m/s, and the share of it that drains.
const K: f64 = 1e-4;
const DRAINS: f64 = 0.35;
/// The width of the strip, cells: its middle row is the one read, its rows alike.
const ROWS: usize = 3;

/// A strip of sand `long` metres, on rock at 0, its table at `head`.
fn strip(long: usize, head: impl Fn(usize) -> f64) -> Aquifer {
    let sand = Layer { bottom: 0.0, conductivity: K, drains: DRAINS };
    let heads = (0..ROWS * long).map(|i| head(i % long)).collect();
    Aquifer::new([long, ROWS], 1.0, vec![vec![sand]; ROWS * long], heads).unwrap()
}

/// Ground 10 m up, with nothing standing on it.
fn high(cells: usize) -> Vec<Over> {
    vec![Over { floor: 10.0, level: 10.0, soaks: 0.0 }; cells]
}

/// Between a river at 5 m and one at 2 m, 20 m off, the table settles on `h² = 25 − 21 x / 20`: 3.808 m half way. The strip's
/// own long edges are the land's too, so they are set on that curve.
#[test]
fn a_steady_table_is_dupuits_parabola() {
    let parabola = |x: usize| (25.0 - 21.0 * f64::from(u32::try_from(x).unwrap()) / 20.0).sqrt();
    let mut ground = strip(21, parabola);
    for x in 1..20 {
        ground.heads[21 + x] = 3.0;
    }
    let over = high(63);
    for _ in 0..200 {
        ground.step(10_000.0, &over);
    }
    assert!((parabola(10) - 3.808).abs() < 1e-3);
    for x in 0..21 {
        assert!((ground.head(21 + x).unwrap() - parabola(x)).abs() < 1e-9, "{x}: {:?}", ground.head(21 + x));
    }
}

/// A ditch cut `s = 0.1 m` under a table 5 m deep, right across the ground: water comes into it from either side at
/// `s √(T S_y / (π t))` a metre of it, so in a time `t` there have come `4 s √(T S_y t / π)`: 0.1 m, 5e-4 m²/s and 0.35 over six hours give 0.439 m³
/// a metre of ditch (Edelman 1947; Carslaw & Jaeger 1959, §2.4, for heat). What came is what the ground has lost.
#[test]
fn a_ditch_fills_as_edelman_has_it() {
    let (long, wide) = (101, 61);
    let sand = Layer { bottom: 0.0, conductivity: K, drains: DRAINS };
    let mut ground = Aquifer::new([long, wide], 1.0, vec![vec![sand]; long * wide], vec![5.0; long * wide]).unwrap();
    let mut over = high(long * wide);
    for z in 0..wide {
        over[z * long + 50] = Over { floor: 4.9, level: 4.9, soaks: 0.0 };
    }
    let came: f64 = (0..72).map(|_| ground.step(300.0, &over)[30 * long + 50]).sum();
    let lost: f64 = (0..long).map(|x| (5.0 - ground.head(30 * long + x).unwrap()) * DRAINS).sum::<f64>() - 0.1 * DRAINS;
    assert!((came / 0.4388 - 1.0).abs() < 0.015, "{came}");
    assert!((came - lost).abs() < 0.02 * came, "came {came}, lost {lost}");
}

/// Rain that soaks down lifts the table by its depth over the share that drains, and where the table reaches the ground the
/// rest comes out.
#[test]
fn rain_lifts_the_table_until_the_ground_is_full() {
    let mut ground = strip(3, |_| 2.0);
    let mut over = high(9);
    over[4] = Over { floor: 2.1, level: 2.1, soaks: 0.007 };
    let one = ground.step(1.0, &over);
    assert!(one[4] == 0.0 && (ground.head(4).unwrap() - 2.02).abs() < 1e-4);
    let sum: f64 = (0..9).map(|_| ground.step(1.0, &over)[4]).sum();
    assert!((sum - 0.035).abs() < 1e-3 && (ground.head(4).unwrap() - 2.1).abs() < 1e-12, "{sum}");
}
