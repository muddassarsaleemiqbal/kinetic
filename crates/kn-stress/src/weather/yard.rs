//! The weather lab's yard (`weather.md` §8.2, bench 2): steel roofs of parked pickups, black and white in the open and
//! black in a shed with its doors open and in one shut, and a road beside a bridge deck, one under a canopy and one behind a wall that keeps the morning's sun off it ([`Beside`]), all under one place's sun, sky
//! and air. Each is a column of `kn_weather_radiation::ground` with its own dew and frost, so what a clear night does
//! to them (WTH-11a) shows here as it does on every road: the road and the bridge are the very ones the terrain's roads
//! stand on (`kn_couple_weather::roads`), rained and snowed on, draining and salted.
//!
//! Beside them stands what the yard has fitted ([`Fittings`]): a shed under solar panels, and the glass and the air filters of the
//! pickups in the open; and a post feeds five distribution boards, four with their doors off ([`Post`]), which driving rain trips.
//! Behind them a power line's three 100 m spans hang from four wood poles ([`Yard::line`]), iced by freezing rain and brought down
//! by it and the wind.
//!
//! The two in the open have their cabs shut, and bake in the sun ([`Cab`]).
//!
//! A shed is a weathered galvanised sheet roof over a concrete slab, 20 m by 15 m and 5 m to its eaves, its walls at the
//! air's temperature outside. A roof under it sees no sun and no sky, but the sheet, whose heat it takes, and the slab's
//! reflected in it. With the doors open the air inside is the air outside, and the wind blows in as far as they look into it; shut, and taken to be tight, it stands where
//! the sheet, the walls and the slab hold it, by the surface resistances of ISO 6946:2017, table 7.

use kn_atmo::wind::ShelterBox;
use kn_couple_weather::{
    Battered, Beside, Cab, CabSpec, Conductor, Controls, Day, Fall, Overhead, Pole, Row, Stretch, Surface,
};
use kn_impact::glazing::{Glazing, Kind};
use kn_impact::{Character, Panel};
use kn_math::{DQuat, DVec3};
use kn_terrain_world::Caster;
use kn_units::{
    Amps, JoulesPerCubicMeterKelvin, Kelvin, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals, Seconds,
    SquareMeters, WattsPerMeterKelvin, WattsPerSquareMeter,
};
use kn_weather::WeatherWorld;
use kn_weather_radiation::ground::{Base, Column, Layer, Skin, Surroundings};
use kn_weather_radiation::sky::black_body;
use kn_weather_surface::Road;

use super::fittings::{Fittings, seen};
use super::posts::Post;
use super::scenario::whole;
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
/// The open shed as the wind meets it, its doors a gable wide, looking south, out of the prevailing wind's way.
const OPEN_SHED: ShelterBox = ShelterBox {
    base: DVec3::ZERO,
    half_length: Meters::new(10.0),
    half_width: Meters::new(7.5),
    height: Meters::new(5.0),
    yaw: core::f64::consts::FRAC_PI_2,
    eta: 0.15,
    open: 0.8,
    doors: Some(0.0),
};
/// The 2 m wind's share of the 10 m wind (FAO-56 eq. 47), and the ground's share of sunlight thrown back.
const TWO_METRE: f64 = 0.748;
const GROUND: f64 = 0.2;
/// How far the wall's face stands from the middle of the road behind it, and how high it is, m.
const WALL: [f64; 2] = [2.4, 3.0];
/// How deep the ground is held at the season's temperature under a shed's slab, m.
const DEEP: Meters = Meters::new(1.4);

/// A pickup's roof and bonnet, 0.7 mm of DC04-like sheet, 0.3 m to its stiffeners (the pile-up's), and their area; and its
/// laminated windscreen (`damage-wear-impacts.md` §5) and its area seen from above.
const SKIN: Panel = Panel {
    thickness: Meters::new(0.7e-3),
    yield_strength: Pascals::new(210e6),
    ultimate: Pascals::new(330e6),
    ductility: 0.25,
    crease: 0.0,
    reach: Meters::new(0.3),
    character: Character::Ductile,
};
const TOP: SquareMeters = SquareMeters::new(4.5);
const SCREEN: (Glazing, SquareMeters) =
    (Glazing::new(Kind::Laminated { crack: 5.0, tear: 250.0 }), SquareMeters::new(0.8));
/// The seed of the hail that lands on them.
const HAIL: u64 = 0x4A11;
/// How many spans the power line has, and how long each is, m.
const SPANS: u32 = 3;
const SPAN: Meters = Meters::new(100.0);

/// The yard's power line as it hangs now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hangs<'a> {
    /// The spans with their ice, west to east, and the poles they hang from.
    pub spans: &'a [Overhead],
    /// The poles, one more than the spans.
    pub poles: &'a [Pole],
    /// The middle span's tension over its strength.
    pub pull: f64,
    /// How far its middle hangs under its ends.
    pub sag: Meters,
}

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
    /// The road where a canopy stands over it.
    Canopied,
    /// The road along the west side of a wall, in its shade until the sun is high.
    Walled,
}

impl Item {
    /// Everything in the yard, in the order it stands.
    pub const ALL: [Self; 8] = [
        Self::BlackOut,
        Self::WhiteOut,
        Self::OpenShed,
        Self::ShutShed,
        Self::Road,
        Self::Bridge,
        Self::Canopied,
        Self::Walled,
    ];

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
            Self::Canopied => "road under a canopy",
            Self::Walled => "road behind a wall",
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
    /// The air's inside a shut cab, for a pickup in the open.
    pub cab: Option<Kelvin>,
    /// The dew or melt, the ice and the hoarfrost on it, g/m².
    pub wet: [f64; 3],
}

/// The yard.
pub struct Yard {
    at: (Meters, Meters),
    /// The four pickups' roofs, in [`Item`]'s order, and the road, the bridge and the road under a canopy; and the sheds' sheet roof and slab.
    roofs: Vec<Column>,
    ways: Stretch,
    /// The road behind its wall.
    walled: Beside,
    sheet: Column,
    slab: Column,
    /// The power line and its poles.
    line: Vec<Overhead>,
    row: Row,
    post: Post,
    /// The black pickup's and the white one's tops in the open, under the hail.
    tops: [Battered; 2],
    /// The same two's cabs, shut.
    cabs: [Cab; 2],
    /// The air's temperature and wind at the line.
    air: (Kelvin, MetersPerSecond),
    /// The way the wind blows, x east and z south, m/s.
    blows: DVec3,
    fittings: Fittings,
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

/// The wall along the walled road's east side, 3 m high with its face 2.4 m from the road's middle, and the share of the sky that it leaves that: all but
/// half of `1 − d / √(d² + h²)`.
fn wall() -> (Caster, f64) {
    let ([away, high], thick) = (WALL, 0.1);
    let hides = 0.5 * (1.0 - away / kn_math::det::hypot(away, high));
    (Caster::wall([away + thick, 0.0], [thick, 15.0], 0.0, Meters::new(high)), 1.0 - hides)
}

/// A shut double cab of `(absorbs, emits)` paint, as warm as the air at `start`.
fn cab((absorbs, emits): (f64, f64), start: Kelvin) -> Cab {
    let [area, ..] = CabSpec::PICKUP.roof;
    Cab::new(CabSpec { roof: [area, absorbs, emits], ..CabSpec::PICKUP }, start)
}

/// The day at `at` on the map under `weather` over `dt` up to `now`, over ground about as warm as its air.
pub(super) fn day(weather: &WeatherWorld, at: (Meters, Meters), (now, dt): (Seconds, Seconds)) -> Option<Day> {
    let sample = weather.weather(at.0, at.1)?;
    let light = seen(weather, now, dt, at, weather.height(at.0, at.1)?)?;
    let wind = MetersPerSecond::new(sample.wind.speed().value() * TWO_METRE);
    let vapour = weather.around(now, at.0, at.1)?.vapour;
    Some(Day::of(&light, (sample.temperature, DVec3::X * wind.value()), vapour, (sample.temperature, GROUND)))
}

/// The way the wind blows at `at` on the map, x east and z south, m/s.
fn blows(weather: &WeatherWorld, at: (Meters, Meters)) -> DVec3 {
    weather.weather(at.0, at.1).map_or(DVec3::ZERO, |s| DVec3::new(s.wind.east.value(), 0.0, -s.wind.north.value()))
}

impl Yard {
    /// The yard at `at` on the map, soaked for two days under `weather` as it stands at `now`, its sun going round.
    #[must_use]
    pub fn new(weather: &WeatherWorld, at: (Meters, Meters), now: Seconds) -> Self {
        let air = weather.weather(at.0, at.1).map_or(Kelvin::STANDARD_AMBIENT, |s| s.temperature);
        let deep = weather.subsoil(now, at.0, at.1, DEEP).unwrap_or(air);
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
            roofs: vec![roof(BLACK), roof(WHITE), roof(BLACK), roof(BLACK)],
            ways: Stretch::new(weather, now, at, &Road::default()),
            walled: Beside::new(weather, now, at, &Road::default(), wall()),
            sheet: sheet(ROOFING, SHEET, Base::Open { emissivity: SHEET.1 }, air),
            slab: Column::new(&[concrete, soil], slab, Base::Deep(deep), deep),
            line: (0..SPANS).map(|_| Overhead::new(Conductor::RABBIT, SPAN)).collect(),
            row: Row::new(1, SPANS, 0),
            post: Post::new(),
            tops: [Battered::new((SKIN, TOP), SCREEN); 2],
            cabs: [BLACK, WHITE].map(|paint| cab(paint, air)),
            air: (air, MetersPerSecond::new(0.0)),
            blows: blows(weather, at),
            fittings: Fittings::new(air),
        };
        let mut before = SOAKED;
        while before > 0.0 {
            before -= STRETCH;
            let then = Seconds::new(now.value() - before);
            if let Some(out) = weather.around(then, at.0, at.1) {
                yard.pass(&out, Seconds::new(STRETCH));
                yard.bake(weather, then, Seconds::new(STRETCH));
            }
        }
        yard
    }

    /// `dt` passes under `weather` as it stands, the sun and the sky as they are at `now`; where it is `live`, what a motor moves is left
    /// to [`Yard::turn`].
    pub(super) fn stand(&mut self, weather: &WeatherWorld, now: Seconds, (dt, live): (Seconds, bool)) {
        let Some(out) = weather.around(now, self.at.0, self.at.1) else { return };
        self.blows = blows(weather, self.at);
        self.ways.step(weather, now, dt, self.at, &Road::default());
        self.walled.step(weather, (now, dt), self.at, &Road::default());
        self.pass(&out, dt);
        self.bake(weather, now, dt);
        self.hail(weather, now, dt);
        let day = day(weather, self.at, (now, dt));
        self.fittings.stand(weather, now, (dt, live), (self.at, &self.cabs[0].within(), day.as_ref()));
        if let Some(sample) = weather.weather(self.at.0, self.at.1) {
            for (n, span) in (0..).zip(&mut self.line) {
                let _ = span.stand(n, &sample, Amps::ZERO, dt);
            }
            let _ = self.row.stand(&mut self.line, &sample);
            self.post.stand(&sample, &weather.sky(now), dt);
            self.air = (sample.temperature, sample.wind.speed());
        }
    }

    /// The sun and the sky of `now` on the two cabs over `dt`.
    fn bake(&mut self, weather: &WeatherWorld, now: Seconds, dt: Seconds) {
        if let Some(day) = day(weather, self.at, (now, dt)) {
            self.cabs.iter_mut().for_each(|cab| cab.stand(&day, (DQuat::IDENTITY, DVec3::ZERO), dt));
        }
    }

    /// The hail of `dt` up to `now` on the pickups in the open, second by second.
    fn hail(&mut self, weather: &WeatherWorld, now: Seconds, dt: Seconds) {
        if weather.bursts().is_empty() {
            return;
        }
        let mut left = dt.value();
        while left > 0.0 {
            left -= 1.0;
            let at = Seconds::new(now.value() - left.max(0.0));
            let Some(fall) = weather.hail(self.at, at) else { continue };
            for (body, top) in (0..).zip(&mut self.tops) {
                top.stand(&fall, Seconds::new(1.0), (HAIL, body, whole(at.value())));
            }
        }
    }

    /// The black pickup's and the white one's tops in the open.
    #[must_use]
    pub const fn tops(&self) -> &[Battered; 2] {
        &self.tops
    }

    /// The pickups' glass and filters, and the shed under solar panels.
    #[must_use]
    pub const fn fittings(&self) -> &Fittings {
        &self.fittings
    }

    /// The motors of what is fitted turn for `dt`, some milliseconds.
    pub(super) fn turn(&mut self, dt: Seconds) {
        self.fittings.turn(dt);
    }

    /// Someone in the parked pickup in the open tries its window's switch.
    pub fn try_window(&mut self) {
        self.fittings.try_window();
    }

    /// Someone presses the switch of the parked pickup's heated windscreen, or a `branch` comes down on that.
    pub fn heat(&mut self, branch: bool) {
        self.fittings.heat(branch);
    }

    /// Someone lifts the parked pickup's bonnet, or pulls it shut; or, `years` on, its struts are older.
    pub fn try_hood(&mut self, years: bool) {
        self.fittings.try_hood(years);
    }

    /// Its power's boards.
    #[must_use]
    pub const fn post(&self) -> &Post {
        &self.post
    }

    /// Where it stands on the map, east and north.
    #[must_use]
    pub const fn place(&self) -> (Meters, Meters) {
        self.at
    }

    /// How the power line hangs.
    #[must_use]
    pub fn line(&self) -> Hangs<'_> {
        let (temperature, wind) = self.air;
        let middle = self.line.get(self.line.len() / 2);
        let pull = middle.map_or(0.0, |s| s.tension(temperature, wind).value() / s.conductor.strength.value());
        let sag = middle.map_or(Meters::ZERO, |s| s.sag(temperature, wind));
        Hangs { spans: &self.line, poles: &self.row.poles, pull, sag }
    }

    /// `dt` passes over the roofs and the sheds under `out`.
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
            rain: KilogramsPerSquareMeterSecond::new(0.0),
            ..*out
        };
        let shut = inside(shut);
        self.slab.step(dt, &shut);
        for (item, column) in Item::ALL.iter().zip(&mut self.roofs) {
            match item {
                Item::OpenShed => {
                    let lets = OPEN_SHED.factor(DVec3::Y, Meters::new(1.0), self.blows);
                    column.step(dt, &Surroundings { wind: out.wind * lets, ..inside(out.air) });
                }
                Item::ShutShed => column.step(dt, &shut),
                Item::BlackOut | Item::WhiteOut | Item::Road | Item::Bridge | Item::Canopied | Item::Walled => {
                    column.step(dt, out);
                }
            }
        }
    }

    /// What each thing reads.
    pub fn readings(&self) -> impl Iterator<Item = Stands> + '_ {
        let roof = |c: &Column| (c.surface(), [c.wet.water, c.wet.ice, c.wet.frost]);
        let way = |s: &Surface| (s.temperature(), [s.film().water, s.film().ice, s.frost()]);
        let read = self
            .roofs
            .iter()
            .map(roof)
            .chain([&self.ways.road, &self.ways.bridge, &self.ways.roofed, &self.walled.surface].map(way));
        Item::ALL.iter().zip(read).map(|(&item, (surface, wet))| Stands {
            item,
            surface,
            cab: match item {
                Item::BlackOut => Some(self.cabs[0].within().air),
                Item::WhiteOut => Some(self.cabs[1].within().air),
                _ => None,
            },
            wet: wet.map(|m| m.value() * 1e3),
        })
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let spans: Vec<(Meters, bool)> = self.line.iter().map(|s| (s.glaze, s.down)).collect();
        let poles: Vec<Option<Fall>> = self.row.poles.iter().map(|p| p.down).collect();
        let [black, white] = &self.cabs;
        let cabs = [black.save()?, white.save()?];
        let line = (spans, poles, self.air, self.tops, self.fittings.save()?, self.post.save()?, cabs);
        part::write(&(&self.roofs, (&self.ways, &self.walled), &self.sheet, &self.slab, line), "the yard")
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let line;
        (self.roofs, (self.ways, self.walled), self.sheet, self.slab, line) = part::read(bytes, "the yard")?;
        let post: Vec<u8>;
        let fittings: Vec<u8>;
        let cabs: [Vec<u8>; 2];
        let (spans, poles): (Vec<(Meters, bool)>, Vec<Option<Fall>>);
        (spans, poles, self.air, self.tops, fittings, post, cabs) = line;
        part::same("the yard's spans and poles", spans.len() + poles.len(), self.line.len() + self.row.poles.len())?;
        self.line.iter_mut().zip(spans).for_each(|(span, saved)| (span.glaze, span.down) = saved);
        self.row.poles.iter_mut().zip(poles).for_each(|(pole, saved)| pole.down = saved);
        self.post.load(&post)?;
        for (cab, bytes) in self.cabs.iter_mut().zip(&cabs) {
            cab.load(bytes, Controls::default())?;
        }
        self.fittings.load(&fittings)
    }

    pub(super) fn mix(&self, h: &mut Hasher) {
        for c in self.roofs.iter().chain([&self.sheet, &self.slab]) {
            c.temperatures().for_each(|t| h.f64(t.value()));
            h.f64(c.wet.total().value());
        }
        self.line.iter().for_each(|s| h.f64(s.glaze.value()));
        h.f64(f64::from(u32::try_from(self.row.fallen()).unwrap_or(u32::MAX)));
        self.tops.iter().for_each(|top| h.f64(top.deepest.value()));
        self.fittings.reads().iter().for_each(|&r| h.f64(r));
        self.post.readings().for_each(|r| h.f64(r.leaked.value()));
        for stands in self.readings() {
            h.f64(stands.surface.value());
            stands.cab.iter().for_each(|t| h.f64(t.value()));
            stands.wet.iter().for_each(|&w| h.f64(w));
        }
    }
}

#[cfg(test)]
mod tests;
