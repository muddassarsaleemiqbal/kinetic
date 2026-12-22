//! The comfort bench's cab (`person-physiology-camera.md` §1.2, PER-16): a pickup's, standing in the same winter gale as the worker beside it, as cold as
//! the gale until its engine's coolant and blower warm it. Its driver's body reads its air, its walls and its blower's draught.

use kn_couple_weather::{Cab, CabSpec, Controls, Day};
use kn_math::{DQuat, DVec3};
use kn_person::physio::thermal::{Medium, Surroundings};
use kn_units::{CubicMetersPerSecond, Kelvin, Seconds, WattsPerKelvin, WattsPerSquareMeter};
use kn_weather_radiation::Irradiance;
use kn_weather_radiation::moist::vapour;

/// The gale, °C and m/s (PER-16), and the longwave of its overcast sky, W/m²: a black body's at −10 °C less a little.
const COLD: f64 = -10.0;
const WIND: f64 = 10.0;
const SKY: f64 = 250.0;
/// The engine's coolant, °C, what its flow through the heater carries, W/K, and the blower at half, m³/s.
const COOLANT: f64 = 85.0;
const CARRIES: f64 = 600.0;
const BLOWER: f64 = 0.05;
/// The gale air's humidity.
const HUMID: f64 = 0.8;

fn celsius(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// The gale at night.
fn gale() -> Day {
    let none = WattsPerSquareMeter::new(0.0);
    Day {
        sun: (-DVec3::Y, -1.0),
        sunlight: (Irradiance::default(), none),
        longwave: WattsPerSquareMeter::new(SKY),
        air: (celsius(COLD), DVec3::X * WIND),
        vapour: vapour(celsius(COLD), HUMID),
        ground: (celsius(COLD), 0.2),
    }
}

/// A cab in the gale, its heater on.
pub(super) struct Heated(Cab);

impl Heated {
    pub fn new() -> Self {
        let mut cab = Cab::new(CabSpec::PICKUP, celsius(COLD));
        cab.adjust(Controls {
            blower: CubicMetersPerSecond::new(BLOWER),
            coolant: Some((celsius(COOLANT), WattsPerKelvin::new(CARRIES))),
            people: 1,
            ..Controls::default()
        });
        Self(cab)
    }

    /// A second passes.
    pub fn second(&mut self) {
        self.0.stand(&gale(), (DQuat::IDENTITY, DVec3::ZERO), Seconds::new(1.0));
    }

    /// What its driver sits in.
    pub fn around(&self) -> Surroundings {
        let within = self.0.within();
        Surroundings {
            medium: Medium::Air,
            temperature: within.air,
            radiant: within.radiant,
            air_speed: within.speed,
            humidity: within.humidity,
        }
    }

    /// The mist or frost of its driver's breath on the inside of its glass, g/m², and the share of the view that is clear of it.
    pub fn mist(&self) -> (f64, f64) {
        let (lies, clear) = self.0.within().mist;
        (1e3 * lies.value(), clear)
    }

    pub fn save(&self) -> Result<Vec<u8>, String> {
        self.0.save()
    }

    pub fn load(bytes: &[u8]) -> Result<Self, String> {
        let mut heated = Self::new();
        let set = *heated.0.set();
        heated.0.load(bytes, set)?;
        Ok(heated)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_person::body::Build;
    use kn_person::physio::{Activity, Physio};

    /// PER-16 with a cab that has to be warmed: ten minutes standing in the gale take the skin under 30 °C. In the cab started cold with its engine hot
    /// it stops falling within 25 minutes and rises from there, its air at 32 °C but its glass and lining near 8 °C; with a dead heater it goes on down,
    /// 4 °C under that by the fiftieth. By hand, 58 W/m² seated, 14 of it breathed and sweated out, through 0.8 clo and the air's film (0.22 m²·K/W)
    /// to 20 °C, the mean of that air and those walls, hold the skin at 29.7 °C.
    #[test]
    fn a_driver_warms_as_the_cab_does() {
        let warms = |blower: f64| {
            let mut body = Physio::new(Build::REFERENCE);
            let storm = Surroundings {
                temperature: celsius(COLD),
                radiant: celsius(COLD),
                air_speed: kn_units::MetersPerSecond::new(WIND),
                ..Surroundings::still_air(celsius(COLD))
            };
            for _ in 0..600 {
                body.step(&Activity::STANDING, &storm, storm.temperature, Seconds::new(1.0));
            }
            let mut skin = [body.body().skin().to_celsius(); 3];
            let mut cab = Heated::new();
            let set = Controls { blower: CubicMetersPerSecond::new(blower), ..*cab.0.set() };
            cab.0.adjust(set);
            for at in skin.iter_mut().skip(1) {
                for _ in 0..1_500 {
                    cab.second();
                    let around = cab.around();
                    body.step(&Activity::SEATED, &around, around.temperature, Seconds::new(1.0));
                }
                *at = body.body().skin().to_celsius();
            }
            (skin, cab.around().temperature.to_celsius())
        };
        let ((warm, air), (cold, still)) = (warms(BLOWER), warms(0.0));
        assert!(warm[0] < 30.0 && warm[1] < warm[2] && (28.5..30.5).contains(&warm[2]), "{warm:?} °C");
        assert!((30.0..35.0).contains(&air) && still < 0.0, "{air} and {still} °C");
        assert!(cold[1] < cold[0] && cold[2] < warm[2] - 4.0, "{cold:?} °C");
    }
}
