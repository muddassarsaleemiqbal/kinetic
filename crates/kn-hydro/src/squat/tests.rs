//! Tuck's sinkage of a parabolic ship by hand, its trim, and Lackenby's speed loss.

use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, SquareMeters};

use super::{Squat, deep_speed};
use crate::Water;

fn sea() -> Water {
    Water {
        density: KilogramsPerCubicMeter::new(1025.0),
        viscosity: PascalSeconds::new(1.22e-3),
        gravity: MetersPerSecondSquared::new(9.806_65),
    }
}

/// A ship 100 m long whose beam and sections are both parabolas, 16 m and 80 m² amidships, its sections pushed `skew` of
/// its half length forward.
fn parabolic(skew: f64) -> Squat {
    let sections: Vec<(f64, f64, f64)> = (0..=200_u32)
        .map(|i| {
            let t = f64::from(i) / 100.0 - 1.0;
            let round = 1.0 - t * t;
            (50.0 * t, 16.0 * round, 80.0 * round * (1.0 + skew * t))
        })
        .collect();
    Squat::from_sections(&sections)
}

/// For `S` and `B` parabolas Tuck's integral is `2 S₀ B₀ / π` by hand, so over its waterplane the ship sinks by
/// `C ∇/L² · F²/√(1 − F²)` with `C = 9/2π` = 1.432, between the 1.41 a gas carrier of 266 m has by the same theory and the
/// 1.5 of Tuck's own ship: 0.29 m at 5 m/s in 8 m. Alike fore and aft it does not trim; fuller forward it goes down by
/// the bow; and past the critical speed it stops sinking and its bow comes up.
#[test]
fn a_parabolic_ship_sinks_as_tuck_says() {
    let water = sea();
    let (depth, speed) = (Meters::new(8.0), MetersPerSecond::new(5.0));
    let [lift, moment] = parabolic(0.0).load(&water, depth, speed);
    let waterplane = 2.0 / 3.0 * 16.0 * 100.0;
    let sinkage = -lift / (1025.0 * 9.806_65 * waterplane);
    let froude: f64 = 25.0 / (9.806_65 * 8.0);
    let volume = 2.0 / 3.0 * 80.0 * 100.0;
    let by_hand = 4.5 / core::f64::consts::PI * volume / 1e4 * froude / (1.0 - froude).sqrt();
    assert!((sinkage / by_hand - 1.0).abs() < 6e-3 && (by_hand - 0.295).abs() < 5e-3, "{sinkage} against {by_hand}");
    assert!(moment.abs() < 1e-6 * lift.abs() * 100.0, "{moment}");
    let [_, bow] = parabolic(0.3).load(&water, depth, speed);
    // Its skew of 0.3 leaves the integral 4/3 of `80 · 0.3 · 16 · 50 / 2π`.
    let trim = 1025.0 * 25.0 / (8.0 * (1.0 - froude).sqrt()) * 25_600.0 / (2.0 * core::f64::consts::PI);
    assert!((bow / -trim - 1.0).abs() < 1.2e-2, "{bow} against {trim}");
    let back = parabolic(0.3).load(&water, depth, MetersPerSecond::new(-5.0));
    assert!((back[1] - bow).abs() < 1e-9 * bow.abs());
    let [fast, up] = parabolic(0.0).load(&water, depth, MetersPerSecond::new(12.0));
    assert!(fast.abs() < 1e-3 * lift.abs() && up > 0.0, "{fast} {up}");
    assert_eq!(parabolic(0.0).load(&water, Meters::new(f64::INFINITY), speed), [0.0; 2]);
}

/// Lackenby by hand: 80 m² amidships at 6 m/s in 10 m loses `0.1242 (0.8 − 0.05)` = 9.3 % to the section and
/// `1 − √tanh(2.724)` = 0.43 % to its waves, so it meets what it would at 6.65 m/s in deep water. Deep water takes nothing.
#[test]
fn the_bed_costs_a_ship_its_speed() {
    let (water, midship, speed) = (sea(), SquareMeters::new(80.0), MetersPerSecond::new(6.0));
    let at = |depth: f64| deep_speed(&water, Meters::new(depth), midship, speed).value();
    assert!((at(10.0) - 6.0 / (1.0 - 0.093_15 - 0.004_31)).abs() < 1e-3, "{}", at(10.0));
    assert!(at(f64::INFINITY) == 6.0 && at(400.0) == 6.0);
}
