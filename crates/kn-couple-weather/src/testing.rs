//! A weather sample for the tests.

use kn_units::{JoulesPerKilogram, Kelvin, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals};
use kn_weather_synoptic::{PrecipKind, Sample, Wind};

/// A sample at 99 800 Pa and 90 % humidity, the wind 6 m/s toward the east and 8 m/s toward the south.
pub(crate) fn sample(celsius: f64, kind: PrecipKind, mm_per_hour: f64) -> Sample {
    Sample {
        pressure: Pascals::new(99_800.0),
        temperature: Kelvin::new(273.15 + celsius).unwrap(),
        dew_point: Kelvin::new(271.0 + celsius).unwrap(),
        humidity: 0.9,
        wind: Wind { east: MetersPerSecond::new(6.0), north: MetersPerSecond::new(-8.0) },
        gust: 0.0,
        cloud: [1.0, 0.5, 0.0],
        rate: KilogramsPerSquareMeterSecond::new(mm_per_hour / 3600.0),
        kind,
        visibility: Meters::new(5000.0),
        energy: JoulesPerKilogram::new(0.0),
        pooled: (kn_units::DeltaKelvin::ZERO, Meters::ZERO),
    }
}

/// Dry, dull air at `celsius` with a sky as warm as it, driven through at `speed` m/s.
pub(crate) fn still(celsius: f64, speed: f64) -> crate::screen::Meets {
    use kn_weather_radiation::ground::Surroundings;
    let air = Kelvin::from_celsius(celsius).unwrap();
    let none = KilogramsPerSquareMeterSecond::new(0.0);
    let around = Surroundings {
        sunlight: kn_units::WattsPerSquareMeter::new(0.0),
        longwave: kn_units::WattsPerSquareMeter::new(5.670_374_419e-8 * air.value().powi(4)),
        air,
        vapour: kn_weather_radiation::moist::vapour(air, 0.7),
        pressure: Pascals::new(101_325.0),
        wind: MetersPerSecond::new(2.0),
        rain: none,
    };
    crate::screen::Meets { around, falls: (PrecipKind::None, none), speed: MetersPerSecond::new(speed) }
}
