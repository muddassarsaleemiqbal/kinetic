//! Panels under a clear day's sun and under snow.

use super::*;
use crate::testing::sample;
use kn_units::Meters;
use kn_weather::world::light;
use kn_weather_synoptic::Calendar;

fn degrees(d: f64) -> Radians {
    Radians::new(d * core::f64::consts::PI / 180.0)
}

/// The day's light on panels sloped `tilt` facing south at 50° N on day `day` of the short year, kWh/m².
fn day(tilt: f64, day: f64) -> f64 {
    let calendar = Calendar::default();
    let clear = kn_weather_synoptic::Sample { cloud: [0.0; 3], ..sample(10.0, PrecipKind::None, 0.0) };
    let panels = Tilted::new(degrees(tilt), degrees(180.0));
    (0..144_u32)
        .map(|n| {
            let now = Seconds::new(day * 86_400.0 + 600.0 * f64::from(n));
            let sky = light(&calendar, now, degrees(50.0), degrees(0.0), Meters::new(0.0), &clear);
            panels.falls(&sky, false).value() / 6_000.0
        })
        .sum()
}

/// Facing south at 50° N in midwinter, panels sloped 60° get twice what flat ones do and more; in midsummer flat ones get
/// more; and none give anything at midnight.
#[test]
fn a_steep_panel_wins_the_winter() {
    let (steep, flat) = (day(60.0, 107.0), day(0.0, 107.0));
    assert!(steep > 2.0 * flat && flat > 0.5, "{steep} {flat}");
    let (steep, flat) = (day(60.0, 52.0), day(0.0, 52.0));
    assert!(flat > steep && (6.0..9.5).contains(&flat), "{steep} {flat}");
}

/// Six hours of 2 mm/h of dry snow shut a 30° panel's light off; on a warm day it melts away, and off a 45° one it slides at
/// once.
#[test]
fn snow_shuts_a_panel_until_it_slides_or_melts() {
    let (mut low, mut steep) = (Tilted::new(degrees(30.0), degrees(180.0)), Tilted::new(degrees(45.0), degrees(180.0)));
    let (snows, thaws) = (sample(-5.0, PrecipKind::DrySnow, 2.0), sample(4.0, PrecipKind::None, 0.0));
    let (dark, day) = (WattsPerSquareMeter::new(50.0), WattsPerSquareMeter::new(400.0));
    for panels in [&mut low, &mut steep] {
        (0..36).for_each(|_| panels.stand(&snows, dark, Seconds::new(600.0)));
        assert!(panels.passes() < 0.01, "{}", panels.passes());
        panels.stand(&thaws, day, Seconds::new(600.0));
    }
    assert!(steep.passes() == 1.0 && low.passes() < 0.05, "{} {}", steep.passes(), low.passes());
    (0..12 * 6).for_each(|_| low.stand(&thaws, day, Seconds::new(600.0)));
    assert!(low.passes() == 1.0, "{}", low.passes());
}

/// On a clear midsummer day a tree 10 m tall, 7 m to the west and south of panels 4 m up, takes the late afternoon's sun off them and leaves the morning's: a
/// twelfth of the day's light, and half of that bare.
#[test]
fn a_tree_takes_the_afternoon() {
    use kn_terrain_world::Caster;
    let calendar = Calendar::default();
    let clear = kn_weather_synoptic::Sample { cloud: [0.0; 3], ..sample(20.0, PrecipKind::None, 0.0) };
    let panels = Tilted::new(degrees(40.0), degrees(180.0));
    let over = |hours: core::ops::Range<u32>, tree: Option<Caster>| -> f64 {
        let light = |n: u32| {
            let now = Seconds::new(52.0 * 86_400.0 + 600.0 * f64::from(n));
            let sky = light(&calendar, now, degrees(50.0), degrees(0.0), Meters::new(0.0), &clear);
            let lit = crate::slope(&sky).zip(tree).map_or(1.0, |(s, t)| t.passes([0.0, 4.0, 0.0], s));
            panels.falls_past(&sky, false, lit).value() / 6_000.0
        };
        (6 * hours.start..6 * hours.end).map(light).sum()
    };
    let tree = |leaves| Some(Caster::tree([-6.0, 0.0, 3.5], Meters::new(10.0), leaves));
    assert_eq!(over(0..12, None), over(0..12, tree(true)));
    let [open, leafy, bare] = [None, tree(true), tree(false)].map(|t| over(0..24, t));
    println!("{open:.2} {bare:.2} {leafy:.2} kWh/m²");
    assert!(
        (leafy / open - 0.92).abs() < 0.02 && (open - bare) / (open - leafy) < 0.6 && bare < open,
        "{open} {bare} {leafy}"
    );
}
