//! W4's parked vehicles (`weather.md` §5.1): electric pickups standing through the skipped year, every other one in an
//! unheated shed. Hour by hour each one's place gives:
//!
//! - its NMC pack, at half charge and as warm as the air, its calendar fade (Schmalstieg's law, `kn-storage`);
//! - its chipped steel panel its rust, by ISO 9224 in the hour's air (`kn_couple_weather::open_air`) and under the salt that
//!   lies on it: the sea's wind and the passing traffic's spray bring it, and the rain washes it. Under a roof the air is C2,
//!   ISO 9223:2012 annex C's class for unheated buildings;
//! - its brake fluid the water that the hour's damp drives through its hoses, faster in the heat (`kn_wear::BrakeFluid`);
//! - and in the open its roof's temperature: a dark paint's energy balance under the sun, the sky and the wind
//!   (WTH-10's roof), or the snow's where snow lies on it.

use kn_atmo::saturation_pressure;
use kn_corrosion::{Class, Finish, Grime, Metal, Surface};
use kn_couple_weather::{open_air, road_spray, weathered};
use kn_storage::cell::Chemistry;
use kn_storage::lithium::{Aged, Ageing, ageing, stress};
use kn_units::{Kelvin, Meters, MetersPerSecond, Seconds};
use kn_wear::{BrakeFluid, Grade};
use kn_weather::WeatherWorld;
use kn_weather_radiation::{Exposure, ground::convection};

use crate::Hasher;
use crate::save::part;

/// How long between two readings of a parked vehicle's weather.
pub(super) const HOUR: f64 = 3_600.0;
/// A parked pack's state of charge and its cells' size, Ah.
const CHARGE: f64 = 0.5;
const CELL: f64 = 5.0;
/// A dark roof's absorptivity and emissivity (`weather-radiation.md` §5.1, WTH-10).
const TAKES: f64 = 0.85;
const EMITS: f64 = 0.90;
/// How far the hour's traffic drives past a car through the road's film, as its spray reaches it, m.
const PASSING: f64 = 1_000.0;
/// The 2 m wind's share of the 10 m wind (FAO-56 eq. 47).
const TWO_METRE: f64 = 0.748;

/// One vehicle.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Car {
    at: (Meters, Meters),
    indoors: bool,
    cell: Aged,
    panel: Surface,
    /// What lies on it.
    grime: Grime,
    brakes: BrakeFluid,
    /// Its roof's coldest and hottest hours, K.
    roof: (f64, f64),
}

/// The parked vehicles.
pub struct Parked {
    cars: Vec<Car>,
    law: Option<Ageing>,
}

/// What the parked vehicles have come to: how many stand in the open and in all, the most capacity a pack has lost,
/// the most steel a chipped panel has lost in the open and in a shed, and the coldest and hottest roofs, if any hour has
/// passed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stood {
    /// How many stand in the open, and how many in all.
    pub cars: (usize, usize),
    /// The most capacity a pack has lost, a fraction.
    pub fade: f64,
    /// The most steel lost in the open, and in a shed.
    pub rust: (Meters, Meters),
    /// The most water in a car's brake fluid, a mass fraction, and what that boils at.
    pub brakes: (f64, Kelvin),
    /// The coldest and hottest hour of a roof in the open.
    pub roof: Option<(Kelvin, Kelvin)>,
}

impl Parked {
    /// A new vehicle at each of `places`, every other one in a shed.
    #[must_use]
    pub fn new(places: &[(Meters, Meters)]) -> Self {
        let mut panel = Surface::new(Metal::CarbonSteel, Finish::Painted);
        panel.chip();
        let car = |(n, at): (usize, &(Meters, Meters))| Car {
            at: *at,
            indoors: n % 2 == 1,
            cell: Aged::default(),
            panel,
            grime: Grime::default(),
            brakes: BrakeFluid::fresh(Grade::Dot4),
            roof: (f64::INFINITY, f64::NEG_INFINITY),
        };
        Self { cars: places.iter().enumerate().map(car).collect(), law: ageing(Chemistry::Nmc) }
    }

    /// Where each stands on the map, and whether in a shed.
    pub(super) fn places(&self) -> impl Iterator<Item = ((Meters, Meters), bool)> + '_ {
        self.cars.iter().map(|car| (car.at, car.indoors))
    }

    /// `dt` passes under `weather` as it stands at `now`.
    pub(super) fn stand(&mut self, weather: &WeatherWorld, now: Seconds, dt: Seconds) {
        for car in &mut self.cars {
            let (east, north) = car.at;
            let (Some(sample), Some(cover)) = (weather.weather(east, north), weather.cover(east, north)) else {
                continue;
            };
            if let Some(law) = &self.law {
                let _ = car.cell.gather(law, CELL, sample.temperature.value(), 0.0, dt.value());
                let _ = car.cell.age(law, CELL, stress(CHARGE));
            }
            car.brakes.soak_in(dt, sample.humidity, saturation_pressure(sample.temperature));
            let class = if car.indoors {
                Class::C2
            } else {
                weathered(&mut car.grime, weather, car.at, now, dt);
                let wet = cover.film.water.value() > 0.0;
                if wet {
                    car.grime.wet(&road_spray(&cover.film, Meters::new(PASSING)));
                }
                open_air(weather, car.at).map_or(Class::C2, |air| car.grime.class(&air, wet))
            };
            car.panel.tick(dt, class);
            if car.indoors {
                continue;
            }
            let roof = if cover.snow.water.value() > 0.0 {
                cover.snow.temperature
            } else {
                let height = super::storm::ground_at(weather, car.at);
                let Some(light) = weather.light(now, east, north, height) else { continue };
                let wind = MetersPerSecond::new(sample.wind.speed().value() * TWO_METRE);
                let roof = Exposure {
                    absorptivity: TAKES,
                    emissivity: EMITS,
                    convection: convection(wind),
                    sunlight: light.sunlight.global,
                    longwave: light.longwave,
                    air: sample.temperature,
                };
                roof.equilibrium()
            };
            car.roof = (car.roof.0.min(roof.value()), car.roof.1.max(roof.value()));
        }
    }

    /// What they have come to.
    #[must_use]
    pub fn stood(&self) -> Stood {
        let rust = |indoors: bool| {
            let losses = self.cars.iter().filter(|c| c.indoors == indoors).map(|c| c.panel.loss().value());
            Meters::new(losses.fold(0.0, f64::max))
        };
        let coldest = self.cars.iter().map(|c| c.roof.0).fold(f64::INFINITY, f64::min);
        let hottest = self.cars.iter().map(|c| c.roof.1).fold(f64::NEG_INFINITY, f64::max);
        let mut wettest = BrakeFluid::fresh(Grade::Dot4);
        wettest.water = self.cars.iter().map(|c| c.brakes.water).fold(0.0, f64::max);
        Stood {
            cars: (self.cars.iter().filter(|c| !c.indoors).count(), self.cars.len()),
            fade: self.law.as_ref().map_or(0.0, |law| self.cars.iter().map(|c| c.cell.fade(law)).fold(0.0, f64::max)),
            rust: (rust(false), rust(true)),
            brakes: (wettest.water, wettest.boiling_point()),
            roof: Kelvin::new(coldest).zip(Kelvin::new(hottest)),
        }
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        part::write(&self.cars, "the parked vehicles")
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.cars = part::read(bytes, "the parked vehicles")?;
        Ok(())
    }

    pub(super) fn mix(&self, h: &mut Hasher) {
        for car in &self.cars {
            let (calendar, ..) = car.cell.parts();
            for x in [calendar, car.panel.loss().value(), car.brakes.water, car.roof.0, car.roof.1] {
                h.f64(x);
            }
        }
    }
}
