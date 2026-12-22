use super::*;
use kn_atmo::{Cloud, SurfaceWeather};

fn storm(wind: f64) -> Air<'static> {
    Air {
        weather: SurfaceWeather::STANDARD,
        humidity: 0.8,
        wind10: DVec3::new(0.6 * wind, 0.0, -0.8 * wind),
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::new(0.0),
        decks: Default::default(),
        cloud: Cloud::default(),
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    }
}

/// WTH-18 (b)'s boom tip: 45 m up over open country (z₀ 0.03 m) in a 14 m/s storm, the log law gives
/// 14 ln(45 / 0.03) / ln(10 / 0.03) = 17.625 m/s, past a crane chart's 9.8 m/s; at 10 m it reads the 14 m/s.
/// Tolerance 2 % (WTH-18's), met to 1e-9.
#[test]
fn a_boom_tip_reads_the_wind_aloft() {
    let ground = Meters::new(120.0);
    let tip = cup_wind(&storm(14.0), DVec3::new(5.0, 165.0, -3.0), &Lie::flat(ground), Seconds::ZERO).value();
    let want = 14.0 * libm::log(45.0 / 0.03) / libm::log(10.0 / 0.03);
    assert!((tip - want).abs() < 1e-9, "{tip} m/s, expected {want} m/s");
    assert!((want - 17.625).abs() < 1e-3);
    let mast = cup_wind(&storm(14.0), DVec3::new(0.0, 130.0, 0.0), &Lie::flat(ground), Seconds::ZERO).value();
    assert!((mast - 14.0).abs() < 1e-9, "{mast} m/s at 10 m");
}
