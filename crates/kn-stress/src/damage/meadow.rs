//! A grass fire (`damage-wear-impacts.md` §7, bench 5's third station): a meadow of tall dry grass with a pickup left in it, a farm track 3 m wide across
//! it and a road 12 m wide past that. Lit along its upwind end it runs with the wind, reaches over the track, takes the pickup's tyres as it passes and stops
//! at the road, with more grass on its far side.
//!
//! Two things light it by themselves (`kn_fire::kindling`): an 11 kV wire that hangs down from its pole into the grass and passes 12 A to the dry ground, which no
//! fuse notices and a fast earth protection cuts in time, and the pickup's own exhaust, left idling where it stands.
//!
//! What a hand does: light it, let the wire fall or start the engine, turn the wind up or down, soak a strip in front of the track, and have a dry day or a damp one.

use kn_couple_fire::{Blaze, Burning, Field, Square};
use kn_fire::{Bed, Kindling, Solid, Stuff};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Amps, Kelvin, Kilograms, KilogramsPerSquareMeter, Meters, Seconds, SquareMeters};

use crate::damage::yard::{Part, YardPart};

const DT: Seconds = Seconds::new(1.0 / 60.0);
/// How many frames a step of the field takes: its front goes centimetres in one.
const EVERY: u32 = 6;
/// The meadow's squares, a metre each, along x and z.
const SQUARES: [usize; 2] = [72, 24];
/// Where along it the track and the road lie, m.
const TRACK: [f64; 2] = [24.0, 27.0];
const ROAD: [f64; 2] = [48.0, 60.0];
/// The strip that is soaked, and with how much water, kg/m².
const SOAKED: [f64; 2] = [12.0, 22.0];
const WATER: KilogramsPerSquareMeter = KilogramsPerSquareMeter::new(2.0);
/// Where the pickup stands, and its wheels round that, m.
const PICKUP: DVec3 = DVec3::new(38.0, 0.0, 12.0);
const WHEELS: [[f64; 2]; 4] = [[-1.6, -0.8], [-1.6, 0.8], [1.6, -0.8], [1.6, 0.8]];
/// Someone on the road's far edge.
const PERSON: DVec3 = DVec3::new(59.5, 1.2, 12.0);
/// The air, and how much of the water it could hold it does: a dry summer's day, and a damp one.
const AIR: f64 = 30.0;
const HUMID: [f64; 2] = [0.25, 0.95];
/// The wind's steps and its most, m/s, 10 m up.
const WIND: (f64, f64) = (1.0, 12.0);
/// The line's pole, m, how high it holds its wire, where that lies in the grass, what it passes to earth there (11 kV over some 500 Ω of dry ground), and how soon a
/// fast earth protection cuts it, s.
const POLE: DVec3 = DVec3::new(9.5, 0.0, 1.5);
const HOLDS: f64 = 9.0;
const LIES: DVec3 = DVec3::new(9.5, 0.0, 9.5);
const EARTHS: Amps = Amps::new(12.0);
const FAST: f64 = 0.05;
/// Where the exhaust's catalyst hangs in the grass, and its shell's temperature at idle after a hard drive, °C (estimate).
const EXHAUST: DVec3 = DVec3::new(38.5, 0.3, 12.5);
const SHELL: f64 = 450.0;
/// How much of its square a tuft is drawn over.
const TUFT: f64 = 0.86;
/// How far what stands on the ground is drawn into it, m, so that no foot lies in its face.
const SUNK: f64 = 0.05;

/// Where the wheels', the ground's and the squares' ids start, and how many a square has.
const THINGS: usize = 10;
const GROUND: usize = 20;
const FIELD: usize = 100;

/// What the meadow's readouts show.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MeadowReading {
    /// Time since it was built, s.
    pub time: f64,
    /// The wind 10 m up, m/s.
    pub wind: f64,
    /// The water in the grass, a share of its dry weight.
    pub moisture: f64,
    /// All the heat it gives, MW.
    pub heat: f64,
    /// How far along the meadow it has come, m, the longest flame, m, and the share that has burnt.
    pub front: (f64, f64, f64),
    /// Whether it burns past the track and past the road.
    pub past: (bool, bool),
    /// How many of the pickup's tyres burn.
    pub tyres: usize,
    /// Whether the wire is down, and whether it passes current.
    pub wire: (bool, bool),
    /// Whether the pickup's engine idles.
    pub idles: bool,
    /// What falls on someone on the road's far edge, kW/m², and the most that has.
    pub person: (f64, f64),
}

/// The meadow.
pub struct Meadow {
    world: World,
    field: Field,
    blaze: Blaze,
    damp: bool,
    /// How long the wire has lain there, s, and how long it is let.
    wire: Option<(f64, f64)>,
    /// Whether the engine idles.
    pub idles: bool,
    kindling: [Kindling; 2],
    most: f64,
    frames: u32,
}

impl Default for Meadow {
    fn default() -> Self {
        Self::new(false)
    }
}

impl Meadow {
    /// The meadow on a dry day, or a `damp` one, unlit in a wind of 5 m/s.
    #[must_use]
    pub fn new(damp: bool) -> Self {
        let mut world = World::new(Settings::default());
        let [long, wide] = [96.0, 32.0];
        let middle = DVec3::new(36.0, 0.0, 12.0);
        for (size, material, at) in [
            (DVec3::new(long, 2.0, wide), Material::CONCRETE, middle - DVec3::Y),
            (DVec3::new(5.2, 0.3, 1.6), Material::STEEL, PICKUP + DVec3::Y * 0.6),
            (DVec3::new(2.2, 0.8, 1.7), Material::ALUMINIUM, PICKUP + DVec3::new(-0.2, 1.2, 0.0)),
        ] {
            let _ = world.add_body(&BodyDesc::fixed(Shape::cuboid(size), material, Pose::at(at)));
        }
        let bare = |p: DVec3| [TRACK, ROAD].iter().any(|[from, to]| (*from..*to).contains(&p.x));
        let mut field = Field::new(DVec3::ZERO, Meters::new(1.0), SQUARES, |p| Square {
            bed: (!bare(p)).then_some(Bed::TALL_GRASS),
            ..Square::default()
        });
        // It has stood in this air for days.
        let [dry, wet] = HUMID;
        field.dry(air(), if damp { wet } else { dry }, Seconds::new(86_400.0));
        let tyre = Solid::new(Stuff::RUBBER, Kilograms::new(9.0), SquareMeters::new(1.3), air());
        let mut blaze = Blaze::windy(DVec3::X * 5.0);
        blaze.air = air();
        blaze.things = WHEELS.map(|[x, z]| Burning::new(PICKUP + DVec3::new(x, 0.36, z), tyre)).to_vec();
        let kindling = [Kindling::default(); 2];
        Self { world, field, blaze, damp, wire: None, idles: false, kindling, most: 0.0, frames: 0 }
    }

    /// The world, to draw: the ground and the pickup.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Whether its day is damp.
    #[must_use]
    pub const fn damp(&self) -> bool {
        self.damp
    }

    /// Lights it along its upwind end: whether any of it took.
    pub fn light(&mut self) -> bool {
        let upwind = if self.blaze.wind.x < 0.0 { 71.5 } else { 0.5 };
        let row: Vec<DVec3> = self.field.squares().map(|(p, _)| p).filter(|p| (p.x - upwind).abs() < 0.1).collect();
        row.into_iter().filter(|p| self.field.light(*p)).count() > 0
    }

    /// Soaks a strip across it, in front of the track.
    pub fn soak(&mut self) {
        let [from, to] = SOAKED;
        let half = 0.5 * (to - from);
        let row: Vec<DVec3> =
            self.field.squares().map(|(p, _)| p).filter(|p| (p.x - from - half).abs() < half).collect();
        for p in row {
            self.field.wet(p, Meters::new(0.1), WATER);
        }
    }

    /// The wire parts and falls into the grass, on a line with a `fast` earth protection or with fuses only.
    pub fn drop_wire(&mut self, fast: bool) {
        self.wire = Some((0.0, if fast { FAST } else { f64::MAX }));
    }

    /// What the wire and the exhaust do to the grass they lie in over a frame.
    fn kindle(&mut self) {
        let mut arcs = false;
        if let Some((lain, most)) = &mut self.wire {
            *lain += DT.value();
            arcs = *lain <= *most;
        }
        let shell = Kelvin::from_celsius(SHELL).filter(|_| self.idles);
        let wet = |at| self.field.at(at).map_or(1.0, |s| s.moisture);
        let takes = [
            if arcs { Kindling::arc_takes(EARTHS, wet(LIES)) } else { None },
            shell.and_then(|t| Kindling::touch_takes(t, wet(EXHAUST))),
        ];
        for ((place, takes), at) in self.kindling.iter_mut().zip(takes).zip([LIES, EXHAUST]) {
            if place.step(takes, DT) {
                self.field.light(at);
            }
        }
    }

    /// The wind a step stronger or weaker.
    pub fn blow(&mut self, stronger: bool) {
        let (step, most) = WIND;
        let by = if stronger { step } else { -step };
        self.blaze.wind.x = (self.blaze.wind.x + by).clamp(-most, most);
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        if self.frames.is_multiple_of(EVERY) {
            let wind = self.blaze.wind;
            let flames: Vec<_> = self.blaze.flames().map(|(_, f)| f).collect();
            self.field.lights(&flames);
            self.field.step(wind, DT * f64::from(EVERY));
            self.blaze.round = self.field.flames(wind).collect();
            self.most = self.most.max(self.blaze.flux(PERSON));
        }
        self.kindle();
        self.blaze.step(&mut [], DT);
        self.frames += 1;
    }

    /// What the readouts show.
    #[must_use]
    pub fn reading(&self) -> MeadowReading {
        let burns = || self.field.squares().filter_map(|(p, s)| Some((p.x, s.fire.filter(|f| f.heat.value() > 0.0)?)));
        let past = |x: f64| self.field.squares().any(|(p, s)| p.x > x && s.left < 1.0);
        let grass = || self.field.squares().filter_map(|(_, s)| s.bed.map(|_| s.moisture));
        MeadowReading {
            time: f64::from(self.frames) * DT.value(),
            wind: self.blaze.wind.x,
            moisture: grass().fold(f64::MAX, f64::min),
            heat: burns().map(|(_, f)| f.heat.value()).fold(0.0, |a, b| a + b) / 1e6,
            front: (
                burns().map(|(x, _)| x).fold(0.0, f64::max),
                burns().map(|(_, f)| f.flames.value()).fold(0.0, f64::max),
                self.field.burnt(),
            ),
            past: (past(TRACK[1]), past(ROAD[1])),
            tyres: self.blaze.things.iter().filter(|t| t.solid.burns()).count(),
            wire: (self.wire.is_some(), self.wire.is_some_and(|(lain, most)| lain <= most)),
            idles: self.idles,
            person: (self.blaze.flux(PERSON) / 1e3, self.most / 1e3),
        }
    }

    /// Everything the world does not hold: the track and the road, the wheels, the grass, and the flames.
    #[must_use]
    pub fn parts(&self) -> Vec<YardPart> {
        let mut out = Vec::new();
        let mut put = |id, part, round, size, pose| out.push(YardPart { id, part, round, size, pose });
        let across = f64::from(u32::try_from(SQUARES[1]).unwrap_or(0));
        for (k, (part, [from, to])) in [(Part::Track, TRACK), (Part::Road, ROAD)].into_iter().enumerate() {
            let at = DVec3::new(0.5 * (from + to), 0.0, 0.5 * across);
            put(GROUND + k, part, false, DVec3::new(to - from, 0.04, across), Pose::at(at));
        }
        put(
            GROUND + 2,
            Part::Plastic,
            false,
            DVec3::new(0.25, HOLDS + SUNK, 0.25),
            Pose::at(POLE + DVec3::Y * 0.5 * (HOLDS - SUNK)),
        );
        if self.wire.is_some() {
            let hangs = LIES - POLE - DVec3::Y * HOLDS;
            let turn = DQuat::from_rotation_arc(DVec3::X, hangs.normalize_or(DVec3::X));
            let at = Pose { position: POLE + DVec3::Y * HOLDS + hangs * 0.5, rotation: turn };
            put(GROUND + 3, Part::Rubber, true, DVec3::new(hangs.length(), 0.04, 0.04), at);
        }
        let lying = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        for (k, t) in self.blaze.things.iter().enumerate() {
            let part = if t.solid.mass.value() <= 0.0 { Part::Char } else { Part::Rubber };
            put(THINGS + k, part, true, DVec3::new(0.25, 0.72, 0.72), Pose { position: t.at, rotation: lying });
        }
        for (k, (at, square)) in self.field.squares().enumerate() {
            let Some(bed) = square.bed else { continue };
            let part = match square.left {
                left if left < 0.3 => Part::Char,
                _ if square.moisture >= bed.damp => Part::Soaked,
                _ => Part::Grass,
            };
            let high = (bed.depth.value() * square.left).max(0.03);
            // No two tufts stand quite as high.
            let high = high * (1.0 - 0.02 * f64::from(u32::try_from(k * 7 % 11).unwrap_or(0)));
            let up = DVec3::Y * (0.5 * (high - SUNK));
            put(FIELD + 2 * k, part, false, DVec3::new(TUFT, high + SUNK, TUFT), Pose::at(at + up));
        }
        let wheels = self.blaze.flames().map(|(k, f)| (THINGS + 5 + k, f));
        let grass = self.field.squares().enumerate().filter(|(_, (_, s))| s.fire.is_some_and(|f| f.heat.value() > 0.0));
        let grass = grass.map(|(k, _)| FIELD + 2 * k + 1).zip(self.field.flames(self.blaze.wind));
        for (id, f) in wheels.chain(grass) {
            let along = f.tip() - f.base;
            let long = along.length().max(0.2);
            let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::Y));
            let wide = f.plume.diameter.clamp(0.1, 4.0);
            put(
                id,
                Part::Flame,
                true,
                DVec3::new(long, wide, wide),
                Pose { position: f.base + along * 0.5, rotation: turn },
            );
        }
        out
    }
}

/// The day's air.
fn air() -> Kelvin {
    Kelvin::from_celsius(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn burns(mut meadow: Meadow, seconds: u32) -> MeadowReading {
        for second in 0..seconds {
            for _ in 0..60 {
                meadow.frame();
            }
            if second % 20 == 0 {
                println!("{:.1?}", meadow.reading());
            }
        }
        let r = meadow.reading();
        println!("ends {r:.3?}");
        r
    }

    /// Lit upwind on a dry day it runs over the track, lights the pickup's tyres and stops at the road, across which someone feels it without being
    /// burnt at once.
    #[test]
    fn it_jumps_the_track_takes_the_pickup_and_stops_at_the_road() {
        let mut meadow = Meadow::new(false);
        assert!(meadow.light());
        let r = burns(meadow, 200);
        assert!(r.past == (true, false) && r.tyres > 0 && r.front.2 > 0.7);
        assert!((0.5..20.0).contains(&r.person.1), "{:?}", r.person);
    }

    /// Dry ground passes too little of a fallen wire's current for a fuse to notice, and the grass is alight within a tenth of a second; a protection that cuts it in 50 ms is in time.
    /// The pickup left idling lights the grass under it within a minute or so, and burns first.
    #[test]
    fn a_wire_or_an_exhaust_starts_it() {
        let lit = |start: &dyn Fn(&mut Meadow), seconds: u32| {
            let mut meadow = Meadow::new(false);
            start(&mut meadow);
            burns(meadow, seconds)
        };
        let (slow, fast) = (lit(&|m| m.drop_wire(false), 20), lit(&|m| m.drop_wire(true), 5));
        assert!(slow.heat > 1.0 && slow.wire == (true, true) && fast.heat < 1e-9 && fast.wire == (true, false));
        let idles = lit(&|m| m.idles = true, 100);
        assert!(idles.tyres > 0 && idles.front.0 > 38.0);
    }

    /// A soaked strip keeps it off the pickup, and on a damp day the grass does not light at all.
    #[test]
    fn water_stops_it() {
        let mut meadow = Meadow::new(false);
        meadow.soak();
        assert!(meadow.light());
        let r = burns(meadow, 120);
        assert!(r.past == (false, false) && r.tyres == 0 && r.heat < 1e-9);
        assert!(!Meadow::new(true).light() || burns(Meadow::new(true), 1).heat < 1e-9);
    }
}
