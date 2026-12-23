//! The weather lab's braking lanes (`weather.md` §8.2, bench 3; WTH-17): five of the traction lab's pickups side by
//! side ([`Cars`]), stopped with ABS from 80 km/h on one road: dry, under rain 2 mm deep, under black ice, salted
//! before the same frost, and under a millimetre of freezing rain's glaze as a warmer rain begins to fall on it. The two frozen lanes come out of the weather's own film: half a millimetre of water cooled to
//! −3 °C on a road's skin, as WTH-14 has it.

use kn_tyre::road::road_grip;
use kn_tyre::season::Shod;
use kn_units::{JoulesPerSquareMeterKelvin, Kelvin, KilogramsPerSquareMeter, Meters, MetersPerSecond};
use kn_weather_surface::ice::FREEZING;
use kn_weather_surface::{Film, Road};

use crate::traction::bench::car::{Cars, Kind, Reading, Stop, Test};

/// Each pickup's speed as its brakes go on, m/s.
const FROM: f64 = 80.0 / 3.6;
/// The rain's film over the texture, kg/m², and the water the frost finds on the road (WTH-14).
const RAIN: f64 = 2.0;
const DAMP: f64 = 0.5;
/// The salt that holds that water liquid down to −8 °C (WTH-14), kg/m².
const SALT: f64 = 0.069;
/// The glaze freezing rain left, 1 mm, and the warm rain standing on it, kg/m².
const GLAZE: f64 = 0.917;
const THAW: f64 = 0.3;
/// The frost: the skin's temperature it ends at, °C from freezing, the heat 2 cm of asphalt stores, J/(m²·K), and what
/// a clear night takes from it each minute, J/m² (WTH-14's 80 W/m²).
const COLD: f64 = -3.0;
const SKIN: f64 = 44_000.0;
const MINUTE: f64 = 80.0 * 60.0;
/// The longest frost, minutes: three hours, five times what freezing half a millimetre takes.
const NIGHT: u32 = 180;
/// Ice's density, kg/m³.
const ICE: f64 = 917.0;
/// 240 Hz steps a beat.
const PER_BEAT: u32 = 4;

/// What lies on a lane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Laid {
    /// Nothing.
    Dry,
    /// Rain, 2 mm deep over the texture.
    Rain,
    /// Black ice.
    Ice,
    /// Brine: the same frost on a salted road.
    Salted,
    /// Rain on a sheet of ice.
    Thaw,
}

impl Laid {
    /// Each, in the lanes' order.
    pub const ALL: [Self; 5] = [Self::Dry, Self::Rain, Self::Ice, Self::Salted, Self::Thaw];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Dry => "dry",
            Self::Rain => "2 mm of rain",
            Self::Ice => "black ice",
            Self::Salted => "salted",
            Self::Thaw => "rain on ice",
        }
    }

    /// What the weather leaves on `road`.
    #[must_use]
    pub fn film(self, road: &Road) -> Film {
        let mass = KilogramsPerSquareMeter::new;
        match self {
            Self::Dry => Film::default(),
            Self::Rain => Film { water: mass(road.texture.value() * 1e3 + RAIN), ..Film::default() },
            Self::Ice => frozen(Film { water: mass(DAMP), ..Film::default() }),
            Self::Salted => frozen(Film { water: mass(DAMP), salt: mass(SALT), ..Film::default() }),
            Self::Thaw => Film { water: mass(THAW), ice: mass(GLAZE), ..Film::default() },
        }
    }
}

/// `film` after a clear night has taken its road's skin to −3 °C.
fn frozen(mut film: Film) -> Film {
    let least = FREEZING + COLD;
    let mut skin = Kelvin::new(FREEZING + 1.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
    for _ in 0..NIGHT {
        skin = Kelvin::new((skin.value() - MINUTE / SKIN).max(least)).unwrap_or(skin);
        skin = film.settle(skin, JoulesPerSquareMeterKelvin::new(SKIN));
    }
    film
}

/// One lane and its pickup.
struct Row {
    laid: Laid,
    /// The ice's share of the dry road's grip.
    grip: f64,
    car: Cars,
    /// Whether it has stood long enough to be left.
    done: bool,
}

/// The five lanes.
pub struct Lanes {
    rows: Vec<Row>,
    worn: bool,
}

impl Lanes {
    /// The pickups set to run up to their lanes, on new treads or on `worn` ones; one that cannot be built is left out.
    #[must_use]
    pub fn new(worn: bool) -> Self {
        let road = Road::default();
        let row = |laid: Laid| {
            let film = laid.film(&road);
            let ice = Meters::new(film.ice.value() / ICE);
            let stop = Stop { from: MetersPerSecond::new(FROM), water: film.above(&road), ice, worn, frost: None };
            let grip = road_grip(stop.water, ice, (Meters::new(0.0), 0.0), road.texture, Shod::default());
            Some(Row { laid, grip, car: Cars::new(Kind::Pickup, Test::Stop(stop))?, done: false })
        };
        Self { rows: Laid::ALL.into_iter().filter_map(row).collect(), worn }
    }

    /// Whether the pickups are on worn treads.
    #[must_use]
    pub const fn worn(&self) -> bool {
        self.worn
    }

    /// Whether a pickup is still on its way.
    #[must_use]
    pub fn busy(&self) -> bool {
        self.rows.iter().any(|r| !r.done)
    }

    /// One 60 Hz beat of each pickup that has not yet stood.
    pub fn beat(&mut self) {
        for row in &mut self.rows {
            for _ in 0..PER_BEAT {
                row.done = row.done || row.car.step();
            }
        }
    }

    /// Each lane, its ice's share of the dry road's grip and its pickup.
    pub fn rows(&self) -> impl Iterator<Item = (Laid, f64, &Cars)> + '_ {
        self.rows.iter().map(|r| (r.laid, r.grip, &r.car))
    }

    /// Each lane's pickup's reading.
    pub fn readings(&self) -> impl Iterator<Item = (Laid, Reading)> + '_ {
        self.rows.iter().map(|r| (r.laid, *r.car.reading()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The air's drag on the 2.5 t pickup, `½ × 1.225 × 1.28 m² / 2,500 kg`, 1/m.
    const DRAG: f64 = 3.136e-4;

    /// How far a stop of `took` metres would have been with no air on it: from `v` at a brake's steady `a`, drag `k v²`
    /// beside it, a stop is `ln(1 + k v² / a) / 2 k` long, and without it `v² / 2 a`.
    fn still(took: f64) -> f64 {
        libm::expm1(2.0 * DRAG * took) / (2.0 * DRAG)
    }

    /// How far each lane's pickup took to stand but for the air's drag on it, in [`Laid::ALL`]'s order.
    fn stopped(worn: bool) -> [f64; 5] {
        let mut lanes = Lanes::new(worn);
        for _ in 0..90 * 60 {
            lanes.beat();
        }
        Laid::ALL.map(|of| {
            let (_, r) = lanes.readings().find(|(laid, _)| *laid == of).unwrap();
            assert!(r.over && r.off.abs() < 0.2, "{of:?}: {r:?}");
            still(r.distance)
        })
    }

    /// WTH-17's braking half: from one speed, the air's drag taken off, a stop is as much longer as its road's grip is less, within
    /// 5 %, 6 % on ice and 8 % on wet ice: the gentler the stop, the less load it shifts forward and so the less of its tyres'
    /// grip it loses to that, and the less of it goes by while the brakes come on. (At 9 m/s, both past, the wet
    /// ice's pickup slows at 0.0492 g and the dry road's at 0.967 g, within 4 % of their grips'.) A tread flooded 2 mm deep
    /// keeps 1 − 0.339 of its dry grip new and 1 − 0.339 × 1.65 at its legal limit (TY-04), ice 0.088 / 1.10 (Svendenius 2007);
    /// half a millimetre of brine lies in the texture, off the tread; and 0.25 mm of rain over a millimetre of ice drains
    /// through its grooves but leaves it 0.054 / 1.10 (Sokolovskij 2007).
    #[test]
    fn wth_17_each_road_stops_a_pickup_as_its_film_has_it() {
        let ([dry, rain, ice, salted, thaw], [_, worn, ..]) = (stopped(false), stopped(true));
        println!(
            "dry {dry:.1} m, rain {rain:.1}, worn in it {worn:.1}, ice {ice:.1}, salted {salted:.1}, rain on ice {thaw:.1}"
        );
        let (wet, frozen) = ([(rain, 0.661, 0.05), (worn, 0.441, 0.05)], [(ice, 0.08, 0.06), (thaw, 0.0491, 0.08)]);
        for (took, grip, within) in wet.into_iter().chain(frozen).chain([(salted, 1.0, 0.001)]) {
            assert!((took * grip / dry - 1.0).abs() < within, "{took} m at {grip} of {dry} m");
        }
    }
}
