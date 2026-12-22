//! Lamb's path over the ground, and how long a wake lasts.

use super::*;

/// 1,100 kg flown at 50 m/s on an 11 m wing: `b₀ = π 11 / 4` = 8.64 m, `Γ₀ = 10,791 / (1.225 · 50 · 8.64)` = 20.4 m²/s, `V₀` = 0.376 m/s, 23 s a spacing.
fn light(rough: f64) -> Shedding {
    Shedding {
        lift: Newtons::new(1_100.0 * 9.81),
        span: Meters::new(11.0),
        density: KilogramsPerCubicMeter::new(1.225),
        speed: MetersPerSecond::new(50.0),
        rough,
    }
}

const CALM: Over<'static> = Over { ground: &|_| 0.0, wind: &|_| DVec3::ZERO };

/// The pair shed over 12.5 m of flight at `height`, left to itself for `t` s: its half spacing, its height and its circulation.
fn after(rough: f64, height: f64, t: f64) -> Option<[f64; 3]> {
    let mut trail = Trail::default();
    let wing = |x: f64| tips(DVec3::new(x, height, 0.0), DVec3::Z, Meters::new(11.0));
    trail.shed(Seconds::new(0.0), wing(0.0), &light(rough), &CALM);
    trail.shed(Seconds::new(SHED), wing(12.5), &light(rough), &CALM);
    trail.tips = None;
    for n in (1..1_000).take_while(|&n| SHED * f64::from(n) <= t) {
        trail.shed(Seconds::new(SHED * f64::from(n + 1)), wing(0.0), &light(rough), &CALM);
        trail.tips = None;
    }
    let mut near = Vec::new();
    trail.near(DVec3::ZERO, Meters::new(1e3), Seconds::new(SHED + t), &mut near);
    let port = near.first()?;
    Some([-port.from.z, port.from.y, port.circulation])
}

/// From 12 m, half its spacing 4.32 m, a pair runs down and out along `1/y² + 1/z²` = 0.0606: it never comes under 4.06 m, and has spread as it slowed.
/// High up it sinks 0.376 m/s, and its first 10 s take it 3.7 m down.
#[test]
fn a_wake_sinks_then_spreads_over_the_ground() {
    let [y, z, _] = after(0.0, 300.0, 10.0).unwrap();
    assert!((300.0 - z - 3.76).abs() < 0.05 && (y - 4.32).abs() < 0.01, "{y} {z}");
    let [y, z, _] = after(0.0, 12.0, 58.0).unwrap();
    let path = 1.0 / (y * y) + 1.0 / (z * z);
    assert!((path / 0.0606 - 1.0).abs() < 0.02, "{path}");
    assert!((4.06..5.2).contains(&z) && y > 7.0, "{y} {z}");
}

/// In air that dissipates 0.004 m²/s³, `ε*` = `(0.004 · 8.64)^⅓ / 0.376` = 0.866 and `T_L` = 0.90: half of it is gone by `T` = 2.2, 50 s; ten times as
/// rough, `ε*` is 1.87 and it is gone at `T_L` + 1.3 = 1.8, 41 s. The three pieces of `T_L` meet.
#[test]
fn rough_air_kills_a_wake() {
    let half = |rough: f64| {
        let first = after(rough, 300.0, 0.0).unwrap()[2];
        (1..60).map(f64::from).find(|&t| after(rough, 300.0, t).is_none_or(|[.., g]| g < 0.5 * first)).unwrap()
    };
    let (gentle, rough) = (half(0.004), half(0.04));
    assert!((40.0..52.0).contains(&gentle) && rough < gentle - 5.0, "{gentle} and {rough} s");
    assert!((links(0.2536) - links(0.2534)).abs() < 0.02 && (links(0.0122) - links(0.0120)).abs() < 0.1);
    assert_eq!(links(0.0), 9.0);
}
