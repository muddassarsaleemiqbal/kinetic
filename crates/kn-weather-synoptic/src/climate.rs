//! The career's short year and the climate it sets (`weather-synoptic.md` §2.1; `PLAN.md` §25). The short year spreads
//! its phase over the real one, so a 28-day season spans a quarter of it while each day stays 24 h long. The climate is
//! a temperate coast at 50° N whose seasons lag the solstices by 28 days (Wallace & Hobbs 2006, ch. 10) and grow wider
//! inland.

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Meters, Seconds};

/// How much colder the air is a metre higher, K (ISO 2533).
pub const LAPSE: f64 = 0.006_5;

/// The thermal diffusivity of moist soil, m²/s: 1.2 W/(m·K) over 2.2 MJ/(m³·K), the subgrade every road stands on.
const SOIL: f64 = 1.2 / 2.2e6;

/// Seconds in a day.
pub const DAY: f64 = 86_400.0;

/// Days in the real year the short year maps onto.
const YEAR_DAYS: f64 = 365.25;

/// The seasons' lag behind the solstices, days.
const LAG_DAYS: f64 = 28.0;

/// The hour of the warmest air, past local noon.
const WARMEST_HOUR: f64 = 15.0;

/// The sea's mixed layer, m deep over the year (C. de Boyer Montégut and others, *J. Geophys. Res.* 109, 2004: 20 m in a middle latitude's summer, past 100 m in its
/// winter), its water's heat capacity, J/(m³·K), and how freely it gives its heat to air over it that is colder, W/(m²·K): R. L. Haney, "Surface
/// thermal boundary condition for ocean circulation models", *J. Phys. Oceanogr.* 1, 1971.
const MIXED: f64 = 50.0;
const SEA_WATER: f64 = 1_025.0 * 3_990.0;
const SEA_GIVES: f64 = 35.0;

/// How far cloud cover C damps the day's swing: by 1 − 0.72 C.
const CLOUD_DAMPING: f64 = 0.72;

/// The career's short year.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Calendar {
    /// Game days in each of the four seasons (at least one).
    pub season_days: f64,
}

impl Default for Calendar {
    fn default() -> Self {
        Self { season_days: 28.0 }
    }
}

impl Calendar {
    /// The short year's length.
    #[must_use]
    pub fn year(&self) -> Seconds {
        Seconds::new(4.0 * self.season_days.max(1.0) * DAY)
    }

    /// The day of the real year that `time` maps onto, 0 on 1 January and below 365.25.
    #[must_use]
    pub fn day_of_year(&self, time: Seconds) -> f64 {
        (time.value() / self.year().value()).rem_euclid(1.0) * YEAR_DAYS
    }

    /// Hours past local midnight at `time`.
    #[must_use]
    pub fn hour(&self, time: Seconds) -> f64 {
        time.value().rem_euclid(DAY) / 3_600.0
    }

    /// The season at `time`: −1 in mid-winter, +1 in mid-summer, −cos(2π (d − 28) / 365.25).
    #[must_use]
    pub fn season(&self, time: Seconds) -> f64 {
        -det::cos(2.0 * core::f64::consts::PI * (self.day_of_year(time) - LAG_DAYS) / YEAR_DAYS)
    }
}

/// The climate of the launch region.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Climate {
    /// The year's mean sea-level air temperature.
    pub mean: Kelvin,
    /// The seasonal half-swing on the coast.
    pub maritime: DeltaKelvin,
    /// What the seasonal half-swing gains well inland.
    pub continental: DeltaKelvin,
    /// The daily half-swing under clear sky on the coast.
    pub daily_maritime: DeltaKelvin,
    /// What the daily half-swing gains well inland.
    pub daily_continental: DeltaKelvin,
    /// The distance inland over which the sea's hold on the air fades by 1/e.
    pub inland_scale: Meters,
}

impl Default for Climate {
    fn default() -> Self {
        Self {
            mean: Kelvin::from_celsius(10.5).unwrap_or(Kelvin::STANDARD_AMBIENT),
            maritime: DeltaKelvin::new(6.5),
            continental: DeltaKelvin::new(5.0),
            daily_maritime: DeltaKelvin::new(2.5),
            daily_continental: DeltaKelvin::new(4.5),
            inland_scale: Meters::new(35_000.0),
        }
    }
}

impl Climate {
    /// How continental the air is `coast` inland: 1 − exp(−d / 35 km), 0 on the coast and at sea.
    #[must_use]
    pub fn continentality(&self, coast: Meters) -> f64 {
        1.0 - det::exp(-coast.value().max(0.0) / self.inland_scale.value().max(1.0))
    }

    /// The sea-level mean air temperature in `season` (−1 to +1) with `continentality`.
    #[must_use]
    pub fn temperature(&self, season: f64, continentality: f64) -> Kelvin {
        let swing = self.maritime.value() + self.continental.value() * continentality;
        self.mean + DeltaKelvin::new(swing * season)
    }

    /// The sea-level ground's temperature `depth` down at `time`, with `continentality`: the year's wave of the mean air
    /// temperature, dying out as exp(−z/d) and coming z/d radians later, d = √(2α/ω) (Kusuda & Achenbach 1965, *ASHRAE
    /// Transactions* 71(1); Carslaw & Jaeger 1959, §2.6). The year is the real one: the short year's seasons stand for it.
    #[must_use]
    pub fn ground(&self, calendar: &Calendar, time: Seconds, depth: Meters, continentality: f64) -> Kelvin {
        let year = YEAR_DAYS * DAY;
        let reach = depth.value().max(0.0) / (SOIL * year / core::f64::consts::PI).sqrt();
        let late = reach / (2.0 * core::f64::consts::PI) * calendar.year().value();
        let season = calendar.season(Seconds::new(time.value() - late));
        self.temperature(season * det::exp(-reach), continentality)
    }

    /// The sea's surface temperature at `time`: its mixed layer follows the coast's mean air as one well-stirred slab, `C dT/dt = λ (T_air − T)`, so its
    /// year swings `1/√(1 + (ωτ)²)` as far and `atan(ωτ)/ω` later, warmest in mid September and coldest in mid March. It holds the day's sun
    /// without showing it (`weather-radiation.md` §3.2). The year is the real one, as [`Self::ground`]'s is.
    #[must_use]
    pub fn sea(&self, calendar: &Calendar, time: Seconds) -> Kelvin {
        let turns = 2.0 * core::f64::consts::PI / (YEAR_DAYS * DAY) * MIXED * SEA_WATER / SEA_GIVES;
        let late = det::atan2(turns, 1.0) / (2.0 * core::f64::consts::PI) * calendar.year().value();
        let season = calendar.season(Seconds::new(time.value() - late));
        self.temperature(season / (1.0 + turns * turns).sqrt(), 0.0)
    }

    /// The daily swing about the mean at `hour` under `cloud` cover (0 to 1): warmest at 15:00, damped by cloud and
    /// a fifth smaller in winter than in summer.
    #[must_use]
    pub fn daily(&self, hour: f64, cloud: f64, season: f64, continentality: f64) -> DeltaKelvin {
        let swing = self.daily_maritime.value() + self.daily_continental.value() * continentality;
        let damped = swing * (1.0 - CLOUD_DAMPING * cloud.clamp(0.0, 1.0)) * (0.9 + 0.1 * season);
        DeltaKelvin::new(damped * det::cos(2.0 * core::f64::consts::PI * (hour - WARMEST_HOUR) / 24.0))
    }
}
