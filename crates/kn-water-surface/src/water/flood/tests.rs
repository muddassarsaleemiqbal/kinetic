//! A flood in a reach against hand values, its own cross-section and its water's account.

use kn_units::{CubicMetersPerSecond, Meters, Seconds};

use crate::water::{Plain, Reach, Station};

/// A channel 20 m wide, 2 m banks, over land that rises 1 in 100, five stations a kilometre apart.
fn reach() -> Reach {
    let station = |n: u32| {
        let down = f64::from(n);
        let bed = Meters::new(10.0 - down);
        Station { at: [1000.0 * down, 0.0], width: Meters::new(20.0), bed, surface: bed }
    };
    let plain = Plain { banks: Meters::new(2.0), rise: 0.01, roughness: 0.06 };
    Reach { stations: (0..5).map(station).collect(), roughness: 0.035, slope: 0.001, plain: Some(plain) }
}

/// Bank full the channel carries Manning's 50.803 m³/s; a metre over, the channel's `60 · 2.5^(2/3) √S / n` = 99.856
/// and the land's `0.75 · 100 · √S / 0.06` = 39.528 m³/s (hand calculation). The speeds the water query gives add up to
/// the same over the whole width, and the river lies 220 m wide.
#[test]
fn over_its_banks_a_river_runs_on_its_land_too() {
    let mut river = reach();
    let width = Meters::new(20.0);
    let full = river.carries(width, Meters::new(2.0)).value();
    let flood = river.carries(width, Meters::new(3.0));
    assert!((full - 50.803_205).abs() < 1e-5, "{full}");
    assert!((flood.value() - 139.385).abs() < 5e-3, "{flood:?}");
    river.settle(flood);
    let wide = river.wide(2).map_or(0.0, Meters::value);
    assert!((wide - 220.0).abs() < 1e-3, "{wide}");
    let n = 22_000_u32;
    let across = |i: u32| {
        let z = -110.0 + 0.01 * (f64::from(i) + 0.5);
        let over = z.abs() - 10.0;
        let deep = if over > 0.0 { 1.0 - 0.01 * over } else { 3.0 };
        river.at(2000.0, z).map_or(0.0, |(_, v)| v.x * deep * 0.01)
    };
    let sum: f64 = (0..n).map(across).sum();
    assert!((sum / flood.value() - 1.0).abs() < 1e-3, "{sum}");
}

/// A two-hour flood of 100 m³/s on a stream of 10: the water kept is what came in less what left, to a millionth; the
/// crest passes the last station later and lower than it came in; and afterwards the stream is back at its depth.
#[test]
fn a_flood_runs_down_the_reach_and_loses_no_water() {
    let mut river = reach();
    let stream = CubicMetersPerSecond::new(10.0);
    river.settle(stream);
    let (before, normal) = (river.volume(), river.runs_at(Meters::new(20.0), stream).value());
    let minute = Seconds::new(60.0);
    let (mut kept, mut crest, mut at) = (0.0, 0.0, 0_u32);
    for n in 0..1_440_u32 {
        let inflow = CubicMetersPerSecond::new(if n < 120 { 100.0 } else { 10.0 });
        let out = river.route(inflow, minute).value();
        kept += (inflow.value() - out) * 60.0;
        if out > crest {
            (crest, at) = (out, n);
        }
    }
    assert!((river.volume() - before - kept).abs() < 1e-6 * 720_000.0, "{kept}");
    assert!(at > 119 && crest < 100.0 && crest > 60.0, "{crest} at {at}");
    let now = river.stations.last().map_or(0.0, |s| (s.surface - s.bed).value());
    assert!((now - normal).abs() < 0.01, "{now} against {normal}");
}
