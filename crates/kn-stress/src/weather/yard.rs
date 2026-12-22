//! The weather lab's yard (`weather.md` §8.2, bench 2): steel roofs of parked pickups, black and white in the open and
//! black in a shed with its doors open and in one shut, and a road beside a bridge deck, all under one place's sun, sky
//! and air. Each is a column of `kn_weather_radiation::ground` with its own dew and frost, so what a clear night does
//! to them (WTH-11a) shows here as it does on every road.
//!
//! A shed is a weathered galvanised sheet roof over a concrete slab, 20 m by 15 m and 5 m to its eaves, its walls at the
//! air's temperature outside. A roof under it sees no sun and no sky, but the sheet, whose heat it takes, and the slab's
//! reflected in it. With the doors open the air inside is the air outside; shut, and taken to be tight, it stands where
//! the sheet, the walls and the slab hold it, by the surface resistances of ISO 6946:2017, table 7.

use kn_units::{
    JoulesPerCubicMeterKelvin, Kelvin, Meters, MetersPerSecond, Seconds, WattsPerMeterKelvin, WattsPerSquareMeter,
};
use kn_weather::WeatherWorld;
use kn_weather_radiation::ground::{Base, Column, Layer, Skin, Surroundings};
use kn_weather_radiation::moist::vapour;
use kn_weather_radiation::sky::black_body;
use kn_weather_synoptic::climate::Climate;

use super::storm::ground_at;
use crate::Hasher;
use crate::save::part;

/// The longest step the yard takes, s: the weather's own stretch of a skip, which a column stands (its time-skip test).
pub(super) const STRETCH: f64 = 600.0;
/// How long the yard has stood under the bench's weather when the bench opens, s.
const SOAKED: f64 = 2.0 * 86_400.0;
/// Solar absorptivity and longwave emissivity (Incropera & DeWitt 2011, Table A.12): black Parsons paint, white acrylic
/// paint, and weathered, oxidised galvanised sheet.
const BLACK: (f64, f64) = (0.98, 0.98);
const WHITE: (f64, f64) = (0.26, 0.90);
const SHEET: (f64, f64) = (0.80, 0.28);
/// The slab's: concrete (the same table).
const SLAB: (f64, f64) = (0.60, 0.88);
/// A roof panel's sheet, m, and a shed's.
const PANEL: f64 = 0.8e-3;
const ROOFING: f64 = 0.7e-3;
/// Plain carbon steel: k, W/(m·K), and ρc, J/(m³·K) (Incropera & DeWitt 2011, Table A.1: ρ 7,854 kg/m³, c 434 J/(kg·K)).
const STEEL: (f64, f64) = (60.5, 7_854.0 * 434.0);
/// A shed's plan and its walls, m².
const PLAN: f64 = 20.0 * 15.0;
const WALLS: f64 = 2.0 * (20.0 + 15.0) * 5.0;
/// ISO 6946:2017, table 7's inside surface resistances, m²·K/W: heat going up, across and down.
const UP: f64 = 0.10;
const ACROSS: f64 = 0.13;
const DOWN: f64 = 0.17;
/// The 2 m wind's share of the 10 m wind (FAO-56 eq. 47), and the air's lapse (ISO 2533), K/m.
const TWO_METRE: f64 = 0.748;
const LAPSE: f64 = 0.0065;

/// What stands in the yard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Item {
    /// The roof of a black pickup in the open.
    BlackOut,
    /// The roof of a white one.
    WhiteOut,
    /// The roof of a black one in a shed with its doors open.
    OpenShed,
    /// The roof of a black one in a shed with its doors shut.
    ShutShed,
    /// A road.
    Road,
    /// A bridge deck.
    Bridge,
}

impl Item {
    /// Everything in the yard, in the order it stands.
    pub const ALL: [Self; 6] =
        [Self::BlackOut, Self::WhiteOut, Self::OpenShed, Self::ShutShed, Self::Road, Self::Bridge];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::BlackOut => "black pickup in the open",
            Self::WhiteOut => "white pickup in the open",
            Self::OpenShed => "black pickup, shed doors open",
            Self::ShutShed => "black pickup, shed doors shut",
            Self::Road => "road",
            Self::Bridge => "bridge deck",
        }
    }
}

/// What one thing in the yard reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stands {
    /// What it is.
    pub item: Item,
    /// Its top face's temperature.
    pub surface: Kelvin,
    /// The dew or melt, the ice and the hoarfrost on it, g/m².
    pub wet: [f64; 3],
}

/// The yard.
#[derive(Clone, Debug)]
pub struct Yard {
    at: (Meters, Meters),
    /// One column for each [`Item`], in order; and the sheds' sheet roof and slab.
    columns: Vec<Column>,
    sheet: Column,
    slab: Column,
}

/// A column of one thin steel sheet of `thickness`, painted `skin`, over `base`.
fn sheet(thickness: f64, (absorbs, emissivity): (f64, f64), base: Base, start: Kelvin) -> Column {
    let layer = Layer {
        thickness: Meters::new(thickness),
        conductivity: WattsPerMeterKelvin::new(STEEL.0),
        heat_capacity: JoulesPerCubicMeterKelvin::new(STEEL.1),
        cells: 1,
    };
    Column::new(&[layer], Skin { albedo: 1.0 - absorbs, emissivity }, base, start)
}

/// The shut shed's air: where the heat from its sheet roof (at `sheet`), its walls (at `out`) and its slab (at `slab`)
/// balances, each face by its resistance for the way its heat goes.
fn shut_air(sheet: f64, slab: f64, out: f64) -> f64 {
    let walls = WALLS / ACROSS;
    let air = |roof: f64, floor: f64| {
        (PLAN / roof * sheet + PLAN / floor * slab + walls * out) / (PLAN / roof + PLAN / floor + walls)
    };
    // Heat goes down off a roof warmer than the air and up to a colder one, and the other way at the slab; the way each
    // goes is read from the air without knowing it, then from the air that gives.
    let guess = air(ACROSS, ACROSS);
    air(if sheet > guess { DOWN } else { UP }, if slab > guess { UP } else { DOWN })
}

impl Yard {
    /// The yard at `at` on the map, soaked for two days under `weather` as it stands at `now`, its sun going round.
    #[must_use]
    pub fn new(weather: &WeatherWorld, at: (Meters, Meters), now: Seconds) -> Self {
        let air = weather.weather(at.0, at.1).map_or(Kelvin::STANDARD_AMBIENT, |s| s.temperature);
        // Deep ground holds the year's mean, less the air's lapse to this height.
        let deep = Climate::default().mean.value() - LAPSE * ground_at(weather, at).value();
        let deep = Kelvin::new(deep).unwrap_or(air);
        let roof = |paint| sheet(PANEL, paint, Base::Shut, air);
        let concrete = Layer {
            thickness: Meters::new(0.2),
            conductivity: WattsPerMeterKelvin::new(1.4),
            heat_capacity: JoulesPerCubicMeterKelvin::new(2_300.0 * 880.0),
            cells: 8,
        };
        let soil = Layer { thickness: Meters::new(1.2), conductivity: WattsPerMeterKelvin::new(1.2), ..concrete };
        let soil = Layer { heat_capacity: JoulesPerCubicMeterKelvin::new(2.5e6), ..soil };
        let slab = Skin { albedo: 1.0 - SLAB.0, emissivity: SLAB.1 };
        let mut yard = Self {
            at,
            columns: vec![roof(BLACK), roof(WHITE), roof(BLACK), roof(BLACK), Column::road(deep), Column::bridge(air)],
            sheet: sheet(ROOFING, SHEET, Base::Open { emissivity: SHEET.1 }, air),
            slab: Column::new(&[concrete, soil], slab, Base::Deep(deep), deep),
        };
        let mut before = SOAKED;
        while before > 0.0 {
            before -= STRETCH;
            yard.stand(weather, Seconds::new(now.value() - before), Seconds::new(STRETCH));
        }
        yard
    }

    /// `dt` passes under `weather` as it stands, the sun and the sky as they are at `now`.
    pub(super) fn stand(&mut self, weather: &WeatherWorld, now: Seconds, dt: Seconds) {
        let (east, north) = self.at;
        let Some(sample) = weather.weather(east, north) else { return };
        let Some(light) = weather.light(now, east, north, ground_at(weather, self.at)) else { return };
        let out = Surroundings {
            sunlight: light.sunlight.global,
            longwave: light.longwave,
            air: sample.temperature,
            vapour: vapour(sample.temperature, sample.humidity),
            pressure: sample.pressure,
            wind: MetersPerSecond::new(sample.wind.speed().value() * TWO_METRE),
        };
        self.pass(&out, dt);
    }

    /// `dt` passes under `out`.
    fn pass(&mut self, out: &Surroundings, dt: Seconds) {
        self.sheet.step(dt, out);
        let (roof, floor) = (self.sheet.surface(), self.slab.surface());
        // What comes down under the sheet: its own glow and the slab's reflected in it.
        let glow = |t: Kelvin| black_body(t).value();
        let down = SHEET.1 * glow(roof) + (1.0 - SHEET.1) * glow(floor);
        let shut = Kelvin::new(shut_air(roof.value(), floor.value(), out.air.value())).unwrap_or(out.air);
        let inside = |air: Kelvin| Surroundings {
            sunlight: WattsPerSquareMeter::new(0.0),
            longwave: WattsPerSquareMeter::new(down),
            air,
            wind: MetersPerSecond::new(0.0),
            ..*out
        };
        let shut = inside(shut);
        self.slab.step(dt, &shut);
        for (item, column) in Item::ALL.iter().zip(&mut self.columns) {
            match item {
                Item::OpenShed => column.step(dt, &inside(out.air)),
                Item::ShutShed => column.step(dt, &shut),
                Item::BlackOut | Item::WhiteOut | Item::Road | Item::Bridge => column.step(dt, out),
            }
        }
    }

    /// What each thing reads.
    pub fn readings(&self) -> impl Iterator<Item = Stands> + '_ {
        Item::ALL.iter().zip(&self.columns).map(|(&item, c)| Stands {
            item,
            surface: c.surface(),
            wet: [c.wet.water, c.wet.ice, c.wet.frost].map(|m| m.value() * 1e3),
        })
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        part::write(&(&self.columns, &self.sheet, &self.slab), "the yard")
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        (self.columns, self.sheet, self.slab) = part::read(bytes, "the yard")?;
        Ok(())
    }

    pub(super) fn mix(&self, h: &mut Hasher) {
        for c in self.columns.iter().chain([&self.sheet, &self.slab]) {
            c.temperatures().for_each(|t| h.f64(t.value()));
            h.f64(c.wet.total().value());
        }
    }
}

#[cfg(test)]
mod tests;
