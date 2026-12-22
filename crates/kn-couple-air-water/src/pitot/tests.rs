//! A pitot tube in clear air, iced, heated and blocked.

use kn_atmo::{Air, AtmoQuery, Cloud, SurfaceWeather, sample_atmo};
use kn_math::DVec3;
use kn_units::KilogramsPerCubicMeter;

use super::*;

/// The standard air at `height`, with half a gram of supercooled drops of 20 µm a cubic metre where `cloudy`.
fn at(height: f64, cloudy: bool) -> AtmoSample {
    let water = KilogramsPerCubicMeter::new(if cloudy { 0.5e-3 } else { 0.0 });
    let air = Air {
        weather: SurfaceWeather::STANDARD,
        humidity: 0.5,
        wind10: DVec3::ZERO,
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::new(0.0),
        decks: Default::default(),
        cloud: Cloud { water, droplet: Meters::new(20e-6) },
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    };
    let query = AtmoQuery {
        pos: DVec3::Y * height,
        terrain_y: Meters::ZERO,
        orography: kn_atmo::wind::Orography::FLAT,
        char_span: Meters::ZERO,
        exclude_emitter: None,
    };
    sample_atmo(&air, &query, Seconds::ZERO)
}

fn tube() -> Pitot {
    Pitot::new((Meters::new(0.012), Meters::new(0.004)), Watts::new(100.0), at(3_000.0, false).pressure)
}

/// Flies it `seconds` at 100 m/s.
fn fly(pitot: &mut Pitot, air: &AtmoSample, seconds: u32, heated: bool) {
    for _ in 0..seconds * 10 {
        pitot.step(air, MetersPerSecond::new(100.0), heated, Seconds::new(0.1));
    }
}

/// At 3,000 m (70.1 kPa, 0.909 kg/m³) 100 m/s has a dynamic pressure of 4.65 kPa with its compressibility, which at sea
/// level is 86.5 m/s: what the indicator reads, and the altimeter 3,000 m. In cloud at −4.5 °C the lip catches 0.05 mm of
/// ice a second and the 4 mm mouth closes in a minute and a half; the drain then lets the reading fall to nothing. With its heater on it
/// never closes.
#[test]
fn an_iced_pitot_tube_reads_no_speed() {
    let mut pitot = tube();
    fly(&mut pitot, &at(3_000.0, false), 5, false);
    assert!((pitot.airspeed().value() - 86.5).abs() < 0.3, "{:?}", pitot.airspeed());
    assert!((pitot.height().value() - 3_000.0).abs() < 5.0, "{:?}", pitot.height());
    let mut warm = pitot;
    let cloud = at(3_000.0, true);
    fly(&mut pitot, &cloud, 60, false);
    assert!(!pitot.is_iced() && pitot.airspeed().value() > 86.0, "{pitot:?}");
    fly(&mut pitot, &cloud, 60, false);
    assert!(pitot.is_iced() && pitot.airspeed().value() < 0.5, "{pitot:?}");
    fly(&mut warm, &cloud, 600, true);
    assert!(warm.ice.thickness == Meters::ZERO && warm.airspeed().value() > 86.0, "{warm:?}");
}

/// Iced over with its drain blocked, its line keeps 74.8 kPa: climbed to 4,000 m, where the air is 61.6 kPa, the indicator
/// reads the 13.1 kPa between them as 143 m/s, whatever the speed. With the static port blocked instead, the altimeter
/// stays at 3,000 m.
#[test]
fn a_blocked_line_reads_height_for_speed() {
    let mut pitot = tube();
    fly(&mut pitot, &at(3_000.0, false), 5, false);
    let mut ported = pitot;
    pitot.blocked.0 = true;
    pitot.ice.thickness = Meters::new(0.005);
    fly(&mut pitot, &at(4_000.0, false), 5, false);
    assert!((pitot.airspeed().value() - 143.0).abs() < 1.5, "{:?}", pitot.airspeed());
    ported.blocked.1 = true;
    fly(&mut ported, &at(4_000.0, false), 5, false);
    assert!((ported.height().value() - 3_000.0).abs() < 5.0 && ported.airspeed().value() < 1.0, "{ported:?}");
}
