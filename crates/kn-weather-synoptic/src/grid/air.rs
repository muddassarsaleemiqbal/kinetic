//! The air at one place (`weather-synoptic.md` §2 to §4): sea-level pressure and its wind from the driver, the air
//! mass from the climate, the fronts and the highs, the day's swing kept at constant vapour so nights grow damp, three
//! cloud decks, the rain or snow and its kind, and the visibility through it.

use kn_math::det;
use kn_units::{
    DeltaKelvin, JoulesPerKilogram, Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeterSecond, Meters, Pascals,
    Radians, Seconds,
};
use kn_weather_radiation::moist::{dew_point, saturation, vapour};

use super::relief::Lie;
use crate::breeze::{blown, onshore};
use crate::climate::LAPSE;
use crate::driver::{FrontWeights, SynopticDriver, fronts};
use crate::phase::{Level, PrecipKind, classify};
use crate::pool::pool;
use crate::visibility::{CLEAN_AIR, fog, haze, rain, range, snow};
use crate::wind::{Wind, geostrophic, gradient_wind, surface};

/// Dry air's gas constant, J/(kg K).
const DRY_GAS: f64 = 287.04;
/// The gas constant of water vapour, J/(kg·K).
const VAPOUR_GAS: f64 = 461.5;

/// Relative humidity above which low cloud forms (Sundqvist, Berge and Kristjánsson 1989).
const CLOUD_HUMIDITY: f64 = 0.8;

/// Rain rates under full bands, mm/h: the warm front's, the cold front's and the low's centre's.
const WARM_RAIN: f64 = 1.8;
const COLD_RAIN: f64 = 6.0;
const CENTRE_RAIN: f64 = 2.0;

/// The hills' own rain that stands under a whole sky of cloud, mm/h: an estimate, a warm front's drizzle.
const CAPPED: f64 = 1.0;

/// The warm sector's lift above the climate, the cold air's drop and the warm nose aloft, K.
const WARM_SECTOR: f64 = 3.5;
const COLD_SECTOR: f64 = 2.5;
const NOSE: f64 = 10.0;

/// The ground under a place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ground {
    /// Its height above the sea.
    pub height: Meters,
    /// Its distance inland from open sea, zero or less at sea.
    pub coast: Meters,
}

/// The weather at one place and moment.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sample {
    /// Sea-level pressure.
    pub pressure: Pascals,
    /// The air's temperature near the ground.
    pub temperature: Kelvin,
    /// Its dew point.
    pub dew_point: Kelvin,
    /// Its relative humidity, 0 to 1.
    pub humidity: f64,
    /// The 10 m wind over open ground.
    pub wind: Wind,
    /// How gusty the storm is, 0 to 1.
    pub gust: f64,
    /// Cover of the low, middle and high decks, 0 to 1.
    pub cloud: [f64; 3],
    /// What falls, liquid equivalent.
    pub rate: KilogramsPerSquareMeterSecond,
    /// What kind it is.
    pub kind: PrecipKind,
    /// How far one can see.
    pub visibility: Meters,
    /// The convective available potential energy, a proxy.
    pub energy: JoulesPerKilogram,
    /// The cold air that lies in its valley: how much colder it is at the floor than the open land's, which `temperature` has in it, and how deep.
    pub pooled: (DeltaKelvin, Meters),
}

/// The fronts of every low at a place, each weight the strongest of any low's, and how much high there is (0 to 1).
fn air_masses(driver: &SynopticDriver, time: Seconds, east: f64, north: f64) -> (FrontWeights, f64) {
    let (mut weights, mut high) = (FrontWeights::default(), 0.0);
    for system in driver.systems() {
        let placed = system.at(time);
        if system.is_low() {
            weights = weights.max(fronts::weights(system, &placed, east, north));
        } else {
            let (dx, dy) = (east - placed.east, north - placed.north);
            let r2 = dx * dx + dy * dy;
            let radius = system.radius.value().max(1.0);
            high += placed.depth / 3_200.0 * det::exp(-r2 / (2.0 * radius * radius));
        }
    }
    (weights, high.clamp(0.0, 1.0))
}

/// The gradient wind's isobar radius at a place: the distance to the system that pushes hardest on the gradient there,
/// positive round a low and negative round a high.
fn curvature(driver: &SynopticDriver, time: Seconds, east: f64, north: f64) -> Meters {
    let mut best = (0.0, f64::INFINITY);
    for system in driver.systems() {
        let (_, slope) = system.pressure(time, east, north);
        let push = det::hypot(slope.east.value(), slope.north.value());
        if push > best.0 {
            let placed = system.at(time);
            let distance = det::hypot(east - placed.east, north - placed.north).max(20_000.0);
            best = (push, if system.is_low() { distance } else { -distance });
        }
    }
    Meters::new(best.1)
}

/// The weather at `place`, east and north, over `ground` at `time` (no earlier than the driver's last sub-step), the ground round
/// it doing what `lie` says.
#[must_use]
pub fn sample(
    driver: &SynopticDriver,
    time: Seconds,
    (east, north): (Meters, Meters),
    ground: Ground,
    lie: &Lie,
) -> Sample {
    let settings = driver.settings();
    let (season, hour) = (settings.calendar.season(time), settings.calendar.hour(time));
    let climate = crate::climate::Climate::default();
    let inland = climate.continentality(ground.coast);
    let (weights, high) = air_masses(driver, time, east.value(), north.value());
    let rain_band = weights.warm_rain.max(weights.cold_rain).max(weights.centre);
    let base = 0.72 - 0.12 * inland;
    let humid = (base + (0.98 - base) * rain_band.max(0.6 * weights.warm_sector) - 0.18 * high).clamp(0.2, 1.0);
    let mass = WARM_SECTOR * weights.warm_sector - COLD_SECTOR * weights.cold_sector + 3.0 * season * high;
    let mean = climate.temperature(season, inland) + DeltaKelvin::new(mass - LAPSE * ground.height.value());
    let low = if humid > CLOUD_HUMIDITY { 1.0 - det::sqrt((1.0 - humid) / (1.0 - CLOUD_HUMIDITY)) } else { 0.0 };
    let daytime = det::max(0.0, det::cos(2.0 * core::f64::consts::PI * (hour - 15.0) / 24.0));
    let summer = season.max(0.0);
    let showers = weights.warm_sector * summer * daytime;
    let cloud = [
        low.max(rain_band).max(0.7 * showers).max(lie.rain.value() * 3_600.0 / CAPPED).clamp(0.0, 1.0),
        weights.warm_rain.max(0.8 * weights.cold_rain).max(weights.centre).max(0.6 * weights.shield),
        weights.shield.max(0.8 * weights.warm_rain),
    ];
    let cover = cloud[0].max(0.8 * cloud[1]).max(0.3 * cloud[2]);
    let dew = dew_point(vapour(mean, humid)).value().min(mean.value());
    let temperature = mean + climate.daily(hour, cover, season, inland) + lie.foehn;
    let (pressure, slope) = driver.pressure(time, east, north);
    let latitude = Radians::new(50.0_f64.to_radians());
    let density = KilogramsPerCubicMeter::new(pressure.value() / (DRY_GAS * temperature.value().max(150.0)));
    let aloft = geostrophic(slope, density, latitude);
    let speed = aloft.speed().value();
    let turned = gradient_wind(aloft.speed(), curvature(driver, time, east.value(), north.value()), latitude);
    let scale = if speed > 1e-9 { turned.value() / speed } else { 1.0 };
    let open = surface(aloft.turned(Radians::new(0.0), scale), 1.0 - inland, latitude);
    let shore = onshore(&climate, &settings.calendar, time, cover);
    let wind = blown(open.turned(Radians::new(0.0), lie.flow), shore, lie.inward, ground.coast);
    let pool = pool(lie.sunk, hour, cover, wind.speed().value());
    let damp = Kelvin::new(dew.min(temperature.value())).unwrap_or(temperature);
    let (temperature, wind) = (temperature + pool.colder, wind.turned(Radians::new(0.0), pool.wind));
    let dew_point = Kelvin::new(dew.min(temperature.value())).unwrap_or(temperature);
    let humidity = (saturation(dew_point).value() / saturation(temperature).value().max(1e-9)).clamp(0.0, 1.0);
    let storms = 1.5 * showers;
    let total = WARM_RAIN * weights.warm_rain + COLD_RAIN * weights.cold_rain + CENTRE_RAIN * weights.centre + storms;
    let convective = COLD_RAIN * weights.cold_rain * (0.3 + 0.7 * summer) + storms;
    let energy = 1_600.0 * weights.warm_sector * summer * daytime + 400.0 * weights.cold_rain;
    let rate = KilogramsPerSquareMeterSecond::new((total / 3_600.0 + lie.rain.value()).max(0.0));
    let kind = precipitation(rate, convective, energy, temperature, NOSE * weights.nose, humidity);
    let speed = wind.speed().value();
    let drifted = sea_fog((temperature, dew_point), climate.sea(&settings.calendar, time), speed, ground.coast);
    let gathers = crate::pool::fog((temperature, damp), &pool);
    let visibility = seen(rate, kind, humidity, fog_water(humidity, speed).max(drifted).max(gathers));
    let gust = (wind.speed().value() / 25.0 + 0.5 * weights.cold_rain).clamp(0.0, 1.0);
    Sample {
        pressure,
        temperature,
        dew_point,
        humidity,
        wind,
        gust,
        cloud,
        rate,
        kind,
        visibility,
        energy: JoulesPerKilogram::new(energy),
        pooled: (pool.colder, pool.deep),
    }
}

/// What falls at `rate` through a standard sounding over the ground's `temperature` with `nose` of warm air laid
/// 800 m to 1.6 km up.
fn precipitation(
    rate: KilogramsPerSquareMeterSecond,
    convective: f64,
    energy: f64,
    temperature: Kelvin,
    nose: f64,
    humidity: f64,
) -> PrecipKind {
    let level = |height: f64, warmer: f64| Level {
        height: Meters::new(height),
        temperature: temperature + DeltaKelvin::new(warmer - LAPSE * height),
    };
    let sounding = [level(0.0, 0.0), level(800.0, nose), level(1_600.0, 0.6 * nose), level(3_000.0, 0.0)];
    let convective = KilogramsPerSquareMeterSecond::new(convective / 3_600.0);
    classify(rate, convective, JoulesPerKilogram::new(energy), &sounding, humidity)
}

/// Fog's water, kg/m³: radiation fog in near-saturated calm air, up to 0.2 g/m³.
fn fog_water(humidity: f64, wind: f64) -> f64 {
    let wet = ((humidity - 0.97) / 0.03).clamp(0.0, 1.0);
    let calm = (1.0 - wind / 3.0).clamp(0.0, 1.0);
    2.0e-4 * wet * calm
}

/// The most water a sea fog holds, kg/m³ (I. Gultepe and others, "Fog research: a review", *Pure Appl. Geophys.* 164, 2007: 0.02 to 0.3 g/m³), and how far
/// inland the last of it reaches, m (an estimate: a haar lies over the shore's few kilometres).
const SEA_FOG: f64 = 3.0e-4;
const ASHORE: f64 = 5_000.0;

/// Sea fog's water, kg/m³: air of `temperature` and `dew` drifted over a sea at `water` cools from under (G. I. Taylor, "The formation of fog and mist",
/// *Q. J. R. Meteorol. Soc.* 43, 1917), taken half way to it, and what vapour it can then not hold hangs in it. A wind over 10 m/s begins to lift it off as low
/// cloud, and by 15 has; `coast` inland it thins to nothing.
pub(super) fn sea_fog((temperature, dew): (Kelvin, Kelvin), water: Kelvin, wind: f64, coast: Meters) -> f64 {
    if water.value() >= dew.value() {
        return 0.0;
    }
    let cooled = 0.5 * (temperature.value() + water.value());
    let Some(cooled) = Kelvin::new(cooled) else { return 0.0 };
    let over = (saturation(dew).value() - saturation(cooled).value()).max(0.0) / (VAPOUR_GAS * cooled.value());
    let stays = ((15.0 - wind) / 5.0).clamp(0.0, 1.0) * (1.0 - coast.value() / ASHORE).clamp(0.0, 1.0);
    over.min(SEA_FOG) * stays
}

/// How far one can see through air of relative humidity `humidity`, what falls and fog of `mist` water, kg/m³.
fn seen(rate: KilogramsPerSquareMeterSecond, kind: PrecipKind, humidity: f64, mist: f64) -> Meters {
    let falling = match kind {
        PrecipKind::None => 0.0,
        PrecipKind::DrySnow | PrecipKind::WetSnow => snow(rate).value(),
        _ => rain(rate).value(),
    };
    let mist = fog(KilogramsPerCubicMeter::new(mist)).value();
    range(CLEAN_AIR + haze(humidity) + kn_units::PerMeter::new(falling + mist))
}
