//! What the weather lab's yard has fitted (`weather.md` §8.2, bench 2): the off-grid [`Shed`] under solar panels, which an oak beside it shades in the afternoon ([`Caster`]), and the glass and
//! the air filters of its two pickups in the open, and a crane's boom laid up beside them ([`LaidUp`]). The black one stands parked and cold; the white one has its engine running, its
//! demister on, its wipers going and its filter drawing what a motorway drive draws, driven into the weather at that speed.

use kn_couple_weather::cab::Within;
use kn_couple_weather::heated::STRIPS;
use kn_couple_weather::screen::Meets;
use kn_couple_weather::{Beam, Day, Heated, Screen, Sight, WetFilter, Wiper, slope};
use kn_net::dc::{Panel, PanelSpec};
use kn_terrain_world::Caster;
use kn_units::{
    CubicMetersPerSecond, Kelvin, KilogramsPerSquareMeter, Meters, MetersPerSecond, NewtonMeters, Radians, Seconds,
    Volts, Watts, WattsPerSquareMeter,
};
use kn_weather::{Light, WeatherWorld};
use kn_weather_synoptic::Sample;

use door::Leaf;
use hood::Lid;

use super::laid_up::{Boom, LaidUp};
use super::shed::{Shed, load};
use crate::save::part;

pub mod door;
pub mod hood;

pub use door::Door;
pub use hood::Hood;

/// How steep a pickup's windscreen is, rad from level (55°).
const RAKE: Radians = Radians::new(0.96);
/// The demister's air, and the drive the white pickup is on: its speed and its engine's air.
const DEMISTS: f64 = 35.0;
const DRIVES: (MetersPerSecond, CubicMetersPerSecond) = (MetersPerSecond::new(28.0), CubicMetersPerSecond::new(0.06));
/// The wipers' motor on a 13.8 V harness: V·s/rad and Ω (a pickup's, as the wiper's own tests have it).
const MOTOR: (f64, f64, f64) = (13.8, 0.028, 0.35);
/// The parked pickup's battery behind its heated windscreen, and the branch that comes down on that: its blow, J, and where across it.
const BATTERY: Volts = Volts::new(12.3);
const BRANCH: (f64, f64) = (90.0, 0.35);
/// The wipers' step, s, and the longest they are run for at the end of a stretch: some strokes there and back.
const FINE: f64 = 1.0 / 240.0;
const STROKES: f64 = 4.0;
/// How often the blades pass in the rest of a stretch, s: about a third as often as they go.
const PASSES: f64 = 4.0;
/// The shed's longest step, s: its controller hunts for the panels' best point step by step, and must keep up with the sun.
const SHED: f64 = 1.0;
/// The oak by the shed: how far east and south of it, m, and how tall it is; the days of the year it is in leaf; and where the panels' corners are from the shed's
/// middle, m east, up and south, half their width and half their slope's run and rise.
const OAK: ([f64; 2], Meters) = ([-6.0, 3.5], Meters::new(10.0));
const LEAFY: core::ops::Range<f64> = 120.0..305.0;
const PANELS: (f64, [f64; 3]) = (4.0, [2.4, 1.5, 1.8]);
/// The shed's battery at the start, 0 to 1.
const CHARGE: f64 = 0.6;

/// What one pickup's glass and filter read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fitted {
    /// The share of the view through its windscreen that is clear, 0 to 1.
    pub clear: f64,
    /// The water, the ice with the frost, and the snow on the glass, g/m².
    pub bears: [f64; 3],
    /// Its wipers' strokes a minute, none while they are off, and whether ice holds them.
    pub wipes: Option<(f64, bool)>,
    /// Where its blades stand in their sweep, 0 parked to 1 at the other end.
    pub swept: f64,
    /// How many times as hard its engine pulls its air through the filter as through a dry one.
    pub filter: f64,
    /// Its heated windscreen, if it has one.
    pub heated: Option<Warmed>,
}

/// What a heated windscreen reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Warmed {
    /// The share of the view through each strip of it that is clear, from one side.
    pub strips: [f64; STRIPS],
    /// Whether it is on, and what it draws, W.
    pub on: bool,
    /// See `on`.
    pub power: Watts,
    /// The charge it has taken from the battery, Ah.
    pub drawn: f64,
    /// The share of its wires that are whole.
    pub whole: f64,
}

/// The running pickup's headlamps.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Headlamps {
    /// Whether it is dark enough for them.
    pub dark: bool,
    /// The beam its driver sees farther by, and what the full beam and the dipped one show.
    pub beam: Beam,
    /// See [`Headlamps::beam`].
    pub shows: [Sight; 2],
}

/// The daylight under which it is dark for a driver, W/m²: civil dusk's few lux and less.
const DARK: f64 = 0.05;

/// What the shed and its panels read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Powered {
    /// The light on the panels' glass.
    pub light: WattsPerSquareMeter,
    /// The share of the sun's beam that the oak beside them lets on to them, and whether that is in leaf.
    pub oak: (f64, bool),
    /// The panels' power, and the load on the sockets.
    pub power: [Watts; 2],
    /// The snow lying on the panels, m.
    pub snow: Meters,
    /// The battery's charge, 0 to 1, and whether the inverter runs.
    pub charge: f64,
    /// Whether the inverter runs.
    pub on: bool,
    /// How warm the battery's coldest cell and its warmest are in their box outside.
    pub cells: [Kelvin; 2],
    /// Whether its charge controller holds off because a cell is freezing.
    pub cold: bool,
}

/// One pickup's.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Car {
    glass: Screen,
    /// Its heated windscreen in the plain one's place, on the parked one.
    heated: Option<Heated>,
    filter: WetFilter,
    wiper: Option<Wiper>,
}

/// The yard's fittings.
pub struct Fittings {
    shed: Shed,
    light: WattsPerSquareMeter,
    oak: (f64, bool),
    load: Watts,
    cars: [Car; 2],
    lamps: Headlamps,
    door: Leaf,
    hood: Lid,
    boom: LaidUp,
}

impl Car {
    fn new(air: Kelvin, runs: bool) -> Self {
        Self {
            glass: Screen::new(RAKE, air),
            heated: (!runs).then(|| Heated::new(RAKE, air)),
            filter: WetFilter::pickup(),
            wiper: runs.then(Wiper::pickup),
        }
    }

    /// `dt` in the weather it `meets`, its parked cab as warm as `cab` has it. Where it is `live` its wipers' motion is [`Car::turn`]'s.
    fn stand(&mut self, meets: &Meets, weather: &Sample, cab: &Within, (dt, live): (Seconds, bool)) {
        if let Some(heated) = &mut self.heated {
            heated.step(meets, (cab.air, BATTERY), dt);
            return;
        }
        let Some(wiper) = &mut self.wiper else {
            self.glass.set_cab(cab.air, false);
            self.glass.step(meets, dt);
            return;
        };
        let warm = Kelvin::from_celsius(DEMISTS).unwrap_or(meets.around.air);
        self.glass.set_cab(warm, true);
        let _ = self.filter.step(weather, DRIVES.1, DRIVES.0, dt);
        if live {
            self.glass.step(meets, dt);
            return;
        }
        let wiped = dt.value().min(STROKES);
        let mut skipped = dt.value() - wiped;
        while skipped > 1e-9 {
            let step = skipped.min(PASSES);
            skipped -= step;
            self.glass.step(meets, Seconds::new(step));
            wiper.sweep(&mut self.glass);
        }
        let mut left = wiped;
        while left > 1e-9 {
            let step = left.min(FINE);
            left -= step;
            self.glass.step(meets, Seconds::new(step));
            self.turn(Seconds::new(step));
        }
    }

    /// Its wipers' motor turns for `dt`, some milliseconds.
    fn turn(&mut self, dt: Seconds) {
        if let Some(wiper) = &mut self.wiper {
            let (volts, k, ohms) = MOTOR;
            // Standing: what turning takes off it is its damping's.
            wiper.turn((NewtonMeters::new(k * volts / ohms), k * k / ohms), &mut self.glass, dt);
        }
    }

    fn reads(&self) -> Fitted {
        let bears = self.heated.as_ref().map_or_else(|| self.glass.bears(), Heated::bears);
        let [water, ice, frost, snow] = bears.map(|m| m.value() * 1e3);
        let heated = self.heated.as_ref().map(|h| Warmed {
            strips: h.clear(),
            on: h.on(),
            power: h.power(BATTERY),
            drawn: h.drawn(),
            whole: h.whole(),
        });
        // All its strips are as wide.
        let mean = heated.map(|h| h.strips.iter().sum::<f64>() / f64::from(u8::try_from(STRIPS).unwrap_or(1)));
        Fitted {
            clear: mean.unwrap_or_else(|| self.glass.clear()),
            heated,
            bears: [water, ice + frost, snow],
            wipes: self.wiper.map(|w| (w.a_minute(), w.held())),
            swept: self.wiper.map_or(0.0, |w| w.swept()),
            filter: self.filter.restricts(),
        }
    }
}

/// The longest stretch the sun is taken to shine or not as it does at its end, s: a cloud takes minutes to pass.
const COMES_AND_GOES: f64 = 60.0;

/// The light at `at` and `height` over a `dt` up to `now`: as the clouds let the sun through at that moment, or for a longer stretch of a skip its mean.
pub(super) fn seen(
    weather: &WeatherWorld,
    now: Seconds,
    dt: Seconds,
    at: (Meters, Meters),
    height: Meters,
) -> Option<Light> {
    if dt.value() > COMES_AND_GOES {
        weather.light(now, at.0, at.1, height)
    } else {
        weather.sunlit(now, at.0, at.1, height)
    }
}

/// The headlamps' two beams where one can see `visibility` by day, clean, on a night as `dark` as that.
fn headlamps(visibility: Meters, dark: bool) -> Headlamps {
    let (beam, shows) = Beam::best(visibility, 1.0);
    Headlamps { dark, beam, shows }
}

/// The share of `light`'s beam that the oak lets on to the panels, the mean of nine places on them, and whether it is in leaf.
fn lit(light: &Light) -> (f64, bool) {
    let leaves = LEAFY.contains(&light.sun.day_of_year());
    let Some(slope) = slope(light) else { return (1.0, leaves) };
    let ([east, south], tall) = OAK;
    let oak = Caster::tree([east, 0.0, south], tall, leaves);
    let (up, [wide, rise, run]) = PANELS;
    // They face south, so their south edge is the low one.
    let place = |a: f64, b: f64| oak.passes([a * wide, up - b * rise, b * run], slope);
    let all: f64 = [-1.0, 0.0, 1.0].iter().flat_map(|&a| [-1.0, 0.0, 1.0].map(|b| place(a, b))).sum();
    (all / 9.0, leaves)
}

impl Fittings {
    /// The fittings in air at `air`.
    pub(super) fn new(air: Kelvin) -> Self {
        Self {
            shed: Shed::new(CHARGE).outside(air),
            light: WattsPerSquareMeter::new(0.0),
            oak: (1.0, false),
            load: Watts::ZERO,
            cars: [Car::new(air, false), Car::new(air, true)],
            lamps: headlamps(Meters::new(f64::INFINITY), false),
            door: Leaf::new(air),
            hood: Lid::new(air),
            boom: LaidUp::new(),
        }
    }

    /// `dt` up to `now` under `weather` at `at` on the map, the parked pickup's cab as `cab` has it. Where it is `live`, what a motor moves
    /// is left to [`Fittings::turn`].
    pub(super) fn stand(
        &mut self,
        weather: &WeatherWorld,
        now: Seconds,
        (dt, live): (Seconds, bool),
        (at, cab, day): ((Meters, Meters), &Within, Option<&Day>),
    ) {
        let (Some(sample), Some(around)) = (weather.weather(at.0, at.1), weather.around(now, at.0, at.1)) else {
            return;
        };
        for (car, speed) in self.cars.iter_mut().zip([MetersPerSecond::new(0.0), DRIVES.0]) {
            car.stand(&Meets { around, falls: (sample.kind, sample.rate), speed }, &sample, cab, (dt, live));
        }
        self.lamps = headlamps(sample.visibility, around.sunlight.value() < DARK);
        let still = MetersPerSecond::new(0.0);
        self.door.stand(&Meets { around, falls: (sample.kind, sample.rate), speed: still }, cab, (dt, live));
        self.boom.stand(&sample, dt);
        let lies = weather.cover(at.0, at.1).map_or(KilogramsPerSquareMeter::new(0.0), |c| c.snow.water);
        let snowy = lies.value() > 0.0;
        self.hood.stand(&sample, lies, (dt, live));
        let light = seen(weather, now, dt, at, Meters::new(0.0));
        self.oak = light.map_or((1.0, false), |l| lit(&l));
        self.light = light.map_or(WattsPerSquareMeter::new(0.0), |l| self.shed.roof.falls_past(&l, snowy, self.oak.0));
        self.shed.roof.stand(&sample, self.light, dt);
        let through = WattsPerSquareMeter::new(self.light.value() * self.shed.roof.passes());
        let cells = Panel::cells_at(&PanelSpec::mono_400(), through, sample.temperature);
        self.load = load(weather.driver().settings().calendar.hour(now));
        if let Some(day) = day {
            self.shed.stand(day);
        }
        let mut left = dt.value();
        while left > 1e-9 {
            let step = left.min(SHED);
            left -= step;
            self.shed.step(through, cells, self.load, Seconds::new(step));
        }
    }

    /// The motors of what is fitted turn for `dt`, some milliseconds.
    pub(super) fn turn(&mut self, dt: Seconds) {
        self.cars.iter_mut().for_each(|car| car.turn(dt));
        self.door.turn(dt);
        self.hood.turn(dt);
    }

    /// The parked pickup's and the running one's.
    #[must_use]
    pub fn cars(&self) -> [Fitted; 2] {
        let [parked, runs] = &self.cars;
        [parked.reads(), runs.reads()]
    }

    /// The running one's headlamps.
    #[must_use]
    pub const fn headlamps(&self) -> Headlamps {
        self.lamps
    }

    /// The parked pickup's door's.
    #[must_use]
    pub const fn door(&self) -> Door {
        self.door.reads()
    }

    /// Someone in the parked pickup tries its window's switch.
    pub(super) fn try_window(&mut self) {
        self.door.try_it();
    }

    /// Someone presses the switch of the parked pickup's heated windscreen; or a `branch` comes down on it.
    pub(super) fn heat(&mut self, branch: bool) {
        let [parked, _] = &mut self.cars;
        if let Some(heated) = &mut parked.heated {
            if branch { heated.strike(BRANCH.0, BRANCH.1) } else { heated.press() }
        }
    }

    /// The parked pickup's bonnet's.
    #[must_use]
    pub fn hood(&self) -> Hood {
        self.hood.reads()
    }

    /// Someone lifts the parked pickup's bonnet, or pulls it shut; or, `years` on, its struts are older.
    pub(super) fn try_hood(&mut self, years: bool) {
        if years { self.hood.age() } else { self.hood.try_it() }
    }

    /// The laid-up crane's boom's.
    #[must_use]
    pub const fn boom(&self) -> Boom {
        self.boom.reads()
    }

    /// The shed's.
    #[must_use]
    pub fn shed(&self) -> Powered {
        let (_, cells, cold) = self.shed.cells();
        Powered {
            light: self.light,
            oak: self.oak,
            power: [self.shed.makes(), self.load],
            snow: self.shed.roof.snow.depth(),
            charge: self.shed.charge(),
            on: self.shed.on(),
            cells,
            cold,
        }
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        part::write(
            &(
                self.shed.save()?,
                (self.light, self.oak),
                self.load,
                (&self.cars, self.lamps),
                &self.door,
                &self.hood,
                self.boom(),
            ),
            "the yard's fittings",
        )
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (shed, boom): (Vec<u8>, Boom);
        (shed, (self.light, self.oak), self.load, (self.cars, self.lamps), self.door, self.hood, boom) =
            part::read(bytes, "the yard's fittings")?;
        self.boom.restore(boom);
        self.shed.load(&shed)
    }

    /// What it reads, for the scene's hash.
    pub(super) fn reads(&self) -> [f64; 12] {
        let ([a, b], shed) = (self.cars(), self.shed());
        [
            a.clear,
            a.bears[1],
            b.clear,
            b.filter,
            shed.light.value(),
            shed.power[0].value(),
            shed.snow.value(),
            shed.charge,
            self.boom().glaze.value(),
            self.door().open[0].value(),
            self.door().draws.value(),
            self.hood().angle.value(),
        ]
    }
}

#[cfg(test)]
mod tests;
