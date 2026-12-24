//! What of a storm's driven vehicles the weather reaches besides their ground: the wind on their panels; their windscreens, wipers,
//! lamps, air filters, sheet and glass ([`Front`]) as they drive through it; their cabs' own air; and their drivers' switches, all
//! on each one's own harness and battery.
//!
//! Every other pickup has filament lamps, the rest diodes. The drivers light them when it rains or snows, in haze and in the dark, on the beam they see farther by ([`Beam::best`]: in fog the dipped one), and keep their
//! heaters blowing on the glass. These pickups are driven by a motor in each hub, so a wet filter is read and starves no engine.

use kn_couple_weather::{Beam, Cab, CabSpec, Controls, Drives, Feed, Front, Lens, Light, Wired};
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_units::{CubicMetersPerSecond, Kelvin, Meters, MetersPerSecond, Seconds, SquareMeters, WattsPerKelvin};
use kn_weather::WeatherWorld;
use kn_weather_synoptic::PrecipKind;

use super::scenario::whole;
use super::yard::day;
use crate::save::{load_stage, part, save_stage};
use crate::shared::electrics::Electrics;
use crate::shared::windage::Windage;
use crate::{Hasher, Stage};

/// The seeds of the vehicles' harnesses and of the hail that lands on them.
const HARNESSES: u64 = 0x61;
const HAIL: u64 = 0x4A12;
/// The air an engine of a pickup's draws standing, m³/s, and for each m/s it drives (estimates: 0.06 at 28 m/s).
const IDLES: f64 = 0.012;
const DRAWS: f64 = 0.0017;
/// Its heater: the coolant's warmth, K, what its flow carries, W/K, and the blower's air, m³/s.
const COOLANT: f64 = 358.0;
const CARRIES: f64 = 300.0;
const BLOWS: f64 = 0.08;
/// The sight, m, and the daylight, W/m², under which drivers light their lamps.
const HAZE: f64 = 1_000.0;
/// The sight of clear air, m.
const CLEAR: f64 = 10_000.0;
const DUSK: f64 = 50.0;
/// The harnesses' step, s.
const STEP: Seconds = Seconds::new(1.0 / 240.0);

/// One driven vehicle's.
struct One {
    front: Front,
    wired: Wired,
    cab: Cab,
    net: usize,
    lamps: bool,
    /// Which beam its driver sees farther by on a dark night, and how far that shows them someone on the road.
    beam: (Beam, Meters),
}

/// The vehicles, their electrics and what the weather has put on them.
pub(super) struct Cabs {
    pub windage: Windage,
    pub vehicles: Vec<(BodyId, DVec3)>,
    electrics: Electrics,
    stage: Stage,
    ones: Vec<One>,
}

/// What one driven vehicle has come to in the weather.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Driven {
    /// The share of the road its driver sees through the windscreen, 0 to 1.
    pub sees: f64,
    /// Its wipers' strokes a minute, whether ice holds them, and whether their fuse has blown.
    pub wipes: (f64, bool, bool),
    /// The share of its lamps' beam that goes where it is aimed.
    pub throws: f64,
    /// Whether its lamps are filaments, and lit.
    pub lamps: (bool, bool),
    /// The beam that its driver sees farther by in the dark, and how far off that shows someone on the road.
    pub beam: (Beam, Meters),
    /// How many times as hard its engine would pull its air through the filter as through a dry one.
    pub filter: f64,
    /// Its cab's air.
    pub cab: Kelvin,
    /// The dents hail has left in it, the deepest, and whether its glass is broken.
    pub hail: (u32, Meters, bool),
}

/// What a save keeps of one: its front, its cab's heat, its lamps' switch.
type Kept = (Front, Vec<u8>, (bool, (Beam, Meters)));

impl Cabs {
    /// `vehicles`, each its body and its outline, m, and `drivers` drivers working their own pickups' switches.
    pub(super) fn new(vehicles: &[(BodyId, DVec3)], drivers: usize) -> Self {
        let mut stage = Stage::new(World::new(Settings::default()));
        let electrics = Electrics::add(&mut stage, drivers, HARNESSES);
        let mut ones = Vec::new();
        // Until the weather's first second they see what a clear night shows.
        let (_, [clear, _]) = Beam::best(Meters::new(CLEAR), 1.0);
        for ((n, bus), k) in electrics.buses().zip(0..vehicles.len()) {
            let start = Kelvin::STANDARD_AMBIENT;
            let front = Front::pickup(if k.is_multiple_of(2) { Light::Filament } else { Light::Diode }, start);
            let Some(net) = stage.nets.get_mut(n) else { continue };
            let wired = Wired::lay(&mut net.net, bus, &front);
            let mut cab = Cab::new(CabSpec::PICKUP, start);
            cab.adjust(heated());
            ones.push(One { front, wired, cab, net: n, lamps: false, beam: (Beam::Full, clear.far) });
        }
        Self { windage: Windage::new(vehicles.iter().copied()), vehicles: vehicles.to_vec(), electrics, stage, ones }
    }

    /// The drivers' switches for step `step`, their networks' step, and the wipers' turn.
    pub(super) fn step(&mut self, step: u64) {
        self.electrics.press(&mut self.stage, step);
        for one in &self.ones {
            if let Some(net) = self.stage.nets.get_mut(one.net) {
                one.wired.press(&mut net.net, &one.front, one.lamps);
            }
        }
        let _ = self.stage.step();
        for one in &mut self.ones {
            if let Some(net) = self.stage.nets.get_mut(one.net) {
                one.wired.turn(&mut net.net, &mut one.front, STEP);
            }
        }
    }

    /// The second up to `now` of `weather` on each, where it stands in `world` and `feed` has that on the map.
    pub(super) fn stand(&mut self, weather: &WeatherWorld, now: Seconds, (world, feed): (&World, &Feed)) {
        let second = Seconds::new(1.0);
        for (k, (one, (body, _))) in (0..).zip(self.ones.iter_mut().zip(&self.vehicles)) {
            let (Some(pose), Some((v, _))) = (world.pose(*body), world.velocity(*body)) else { continue };
            let at = feed.place(Meters::new(pose.position.x), Meters::new(pose.position.z));
            let (Some(sample), Some(around)) = (weather.weather(at.0, at.1), weather.around(now, at.0, at.1)) else {
                continue;
            };
            if let Some(day) = day(weather, at, (now, second)) {
                one.cab.stand(&day, (pose.rotation, v), second);
            }
            let ahead = v.dot(pose.rotation * DVec3::X).max(0.0);
            let drives = Drives {
                speed: MetersPerSecond::new(ahead),
                draws: CubicMetersPerSecond::new(IDLES + DRAWS * ahead),
                cab: (one.cab.within().air, true),
            };
            one.lamps =
                sample.kind != PrecipKind::None || sample.visibility.value() < HAZE || around.sunlight.value() < DUSK;
            let lit = self.stage.nets.get(one.net).map_or_else(Default::default, |net| one.wired.draws(&net.net));
            let hail = weather.hail(at, now).map(|fall| (fall, (HAIL, k, whole(now.value()))));
            let throws = one.front.lamps.iter().map(Lens::throws).sum::<f64>() / 2.0;
            let (beam, [full, dipped]) = Beam::best(sample.visibility, throws);
            one.beam = (beam, if beam == Beam::Full { full.far } else { dipped.far });
            let _ = one.front.stand((&sample, &around), hail, (&drives, lit), second);
        }
    }

    /// What each has come to.
    pub(super) fn readings(&self) -> impl Iterator<Item = Driven> + '_ {
        self.ones.iter().map(|one| {
            let within = one.cab.within();
            let [lens, other] = &one.front.lamps;
            Driven {
                sees: one.front.sees() * within.mist.1,
                wipes: (
                    one.front.wiper.a_minute(),
                    one.front.wiper.held(),
                    self.stage.nets.get(one.net).is_some_and(|net| one.wired.blown(&net.net)),
                ),
                throws: 0.5 * (lens.throws() + other.throws()),
                lamps: (lens.light() == Light::Filament, one.lamps),
                beam: one.beam,
                filter: one.front.filter.restricts(),
                cab: within.air,
                hail: (one.front.top.dents, one.front.top.deepest, one.front.top.broken()),
            }
        })
    }

    /// Adds them to a scene's hash.
    pub(super) fn mix(&self, h: &mut Hasher) {
        self.stage.hash_into(h);
        for one in &self.ones {
            for x in [one.front.glass.clear(), one.front.wiper.phase(), one.front.filter.restricts()] {
                h.f64(x);
            }
            h.f64(one.cab.within().air.value());
        }
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let mut nets = Vec::new();
        save_stage(&self.stage, &mut nets)?;
        let keep = |one: &One| Ok::<Kept, String>((one.front.clone(), one.cab.save()?, (one.lamps, one.beam)));
        let ones = self.ones.iter().map(keep).collect::<Result<Vec<_>, _>>()?;
        part::write(&(&self.windage, nets, ones), "the storm's vehicles")
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (windage, nets, ones): (Windage, Vec<Vec<u8>>, Vec<Kept>) = part::read(bytes, "the storm's vehicles")?;
        if ones.len() != self.ones.len() {
            return Err("the storm's save has other vehicles than this scene".to_owned());
        }
        self.windage = windage;
        load_stage(&mut self.stage, &mut nets.iter())?;
        for (one, (front, cab, (lamps, beam))) in self.ones.iter_mut().zip(ones) {
            one.cab.load(&cab, heated())?;
            (one.front, one.lamps, one.beam) = (front, lamps, beam);
        }
        Ok(())
    }
}

/// The driver's own settings: shut in, the heater open and its blower on.
fn heated() -> Controls {
    Controls {
        open: SquareMeters::new(0.0),
        blower: CubicMetersPerSecond::new(BLOWS),
        coolant: Kelvin::new(COOLANT).map(|warm| (warm, WattsPerKelvin::new(CARRIES))),
        cooling: None,
        recirculates: false,
        people: 1,
    }
}

#[cfg(test)]
mod tests;
