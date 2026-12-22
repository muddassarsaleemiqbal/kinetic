use super::*;
use kn_atmo::turbulence::{scales, turbulence};
use kn_weather::Globe;
use kn_weather_synoptic::{Ground, Settings};

/// Late in a long game the wind veers, and the gusts at a mast go on from where they were: a step of 1/240 s moves the frozen
/// field under it by the wind times the step, a few centimetres, so the air there changes by centimetres a second and does
/// not jump to another part of the field, as the wind of the moment times a week's seconds would have it.
#[test]
fn a_veering_wind_bends_the_gusts_and_does_not_throw_them() {
    let ground = Ground { height: Meters::new(20.0), coast: Meters::new(30_000.0) };
    let mut weather =
        WeatherWorld::new(Settings::default(), Globe::default(), 16, Meters::new(8_000.0), vec![ground; 256]);
    let at = (Meters::new(60_000.0), Meters::new(60_000.0));
    let mut gusts = Gusts::new(7, Meters::new(-60_000.0), Meters::new(60_000.0));
    let field = FrozenField::new(7, SCALE);
    let strength = scales(Meters::new(45.0), MetersPerSecond::new(12.0), MetersPerSecond::new(0.0));
    let mast = DVec3::new(0.0, 45.0, 0.0);
    let mut last: Option<DVec3> = None;
    for n in 0..4_u32 {
        let start = 600_000.0 + 7_200.0 * f64::from(n);
        weather.skip(Seconds::new(start), 1);
        for k in 0..2_u32 {
            gusts.step(&weather, Seconds::new(start + f64::from(k) / 240.0), at);
            let now = turbulence(&Drifting { field: &field, by: gusts.saved().carried }, mast, &strength);
            if k == 1 {
                let moved = (now - last.unwrap()).length();
                assert!(moved < 0.2, "a step moved the gust by {moved} m/s");
            }
            last = Some(now);
        }
    }
    let carried = gusts.saved().carried;
    assert!((0.0..REPEATS).contains(&carried.x) && (0.0..REPEATS).contains(&carried.z) && carried != DVec3::ZERO);
}
