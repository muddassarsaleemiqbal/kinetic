//! A grass fire (`damage-wear-impacts.md` §7, bench 5's third station): a meadow of tall dry grass with a pickup left in it, a farm track 3 m wide across
//! it and a road 12 m wide past that. Lit along its upwind end it runs with the wind, reaches over the track, takes the pickup's tyres as it passes and stops
//! at the road, with more grass on its far side. With spruces along the road's near side their crowns take fire too, and the flakes they throw light that grass over the road.
//!
//! Two things light it by themselves (`kn_fire::kindling`): an 11 kV wire that hangs down from its pole into the grass and passes 12 A to the dry ground, which no
//! fuse notices and a fast earth protection cuts in time, and the pickup's own exhaust, left idling where it stands.
//!
//! What a hand does: light it, let the wire fall or start the engine, turn the wind up or down, soak a strip in front of the track, and have a dry day or a damp one.

use kn_couple_fire::{Blaze, Burning, Conifer, Field, Smoke, Square, Timber};

use super::breathe::Cab;
use kn_fire::{Bed, Kindling, Metal, Solid, Spark, Stuff};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Amps, Kelvin, Kilograms, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds, SquareMeters};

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
/// How high the driver's head is over the ground in the cab, m.
const SEAT: f64 = 1.2;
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
/// The spruces: how far along they stand and where across, m, how high their crowns begin, how wide and high those are, m, and the water in their needles.
const SPRUCES: [f64; 5] = [2.5, 7.0, 12.0, 17.0, 21.5];
const NEAR: f64 = 45.0;
const SPRUCE: (Meters, [Meters; 2], f64) = (Meters::new(1.0), [Meters::new(3.6), Meters::new(9.0)], 1.0);
/// The grinder: where somebody cuts a steel post at the meadow's edge, m, how high the wheel throws its sparks from, which way and how far up, how fast they leave, m/s, and how many a second.
const GRINDER: DVec3 = DVec3::new(33.0, 0.0, 20.0);
const WHEEL: f64 = 0.9;
const THROWN: [f64; 2] = [-1.0, -0.15];
const LEAVES: f64 = 60.0;
const A_SECOND: f64 = 20.0;
/// The flecks it throws, m across: a grinder's are 0.06 to 0.8 mm (Bell 2015), and they go round in this order.
const FLECKS: [f64; 4] = [6.25e-5, 1.5e-4, 3.5e-4, 8e-4];
/// How hot a fleck of mild steel leaves the wheel, °C, before its own burning takes it over (an estimate).
const WHITE: f64 = 1_200.0;
/// Where the exhaust's catalyst hangs in the grass, and its shell's temperature at idle after a hard drive, °C (estimate).
const EXHAUST: DVec3 = DVec3::new(38.5, 0.3, 12.5);
const SHELL: f64 = 450.0;
/// How much of its square a tuft is drawn over.
const TUFT: f64 = 0.86;
/// How far what stands on the ground is drawn into it, m, so that no foot lies in its face.
const SUNK: f64 = 0.05;
/// How far a pole and a trunk are, deeper than the tufts round them.
const ROOT: f64 = 0.15;

/// Where the wheels', the ground's, the spruces' and the squares' ids start (a square has two), and the flakes', after all of those.
const THINGS: usize = 10;
const GROUND: usize = 20;
const TREES: usize = 40;
const FIELD: usize = 100;
const FLAKES: usize = FIELD + 2 * SQUARES[0] * SQUARES[1];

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
    /// Whether somebody is grinding at the meadow's edge.
    pub grinding: bool,
    /// How many of its sparks are in the air.
    pub sparks: usize,
    /// How many of the spruces burn or have, and how many fires their flakes have started.
    pub trees: (usize, u32),
    /// The share of the light that gets through the smoke along the road, end to end at a driver's height.
    pub clear: f64,
    /// What falls on someone on the road's far edge, kW/m², and the most that has.
    pub person: (f64, f64),
    /// The driver in the cab: the monoxide they breathe, ppm, the share of their blood it has taken, %, how far they can
    /// see through the smoke, m, and whether they have been warned to get out.
    pub driver: (f64, f64, f64, bool),
}

/// The meadow.
pub struct Meadow {
    world: World,
    field: Field,
    timber: Timber,
    smoke: Smoke,
    blaze: Blaze,
    damp: bool,
    /// How long the wire has lain there, s, and how long it is let.
    wire: Option<(f64, f64)>,
    /// Whether the engine idles.
    pub idles: bool,
    kindling: [Kindling; 2],
    /// Whether somebody is grinding, the flecks in the air, and how many have been thrown.
    pub grinding: bool,
    sparks: Vec<Spark>,
    thrown: u32,
    /// The cab's air and the driver in it.
    cab: Cab,
    most: f64,
    frames: u32,
}

impl Default for Meadow {
    fn default() -> Self {
        Self::new(false, false)
    }
}

impl Meadow {
    /// The meadow on a dry day, or a `damp` one, unlit in a wind of 5 m/s, bare of trees or with `spruces` along its road.
    #[must_use]
    pub fn new(damp: bool, spruces: bool) -> Self {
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
        let (base, size, water) = SPRUCE;
        let trees =
            SPRUCES.iter().filter(|_| spruces).map(|z| Conifer::new(DVec3::new(NEAR, 0.0, *z), base, size, water));
        let timber = Timber::new(trees.collect());
        let kindling = [Kindling::default(); 2];
        let (grinding, sparks, thrown) = (false, Vec::new(), 0);
        Self {
            world,
            field,
            timber,
            smoke: Smoke::default(),
            cab: Cab::new(),
            blaze,
            damp,
            wire: None,
            idles: false,
            kindling,
            grinding,
            sparks,
            thrown,
            most: 0.0,
            frames: 0,
        }
    }

    /// The world, to draw: the ground and the pickup.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The smoke over it.
    #[must_use]
    pub const fn smoke(&self) -> &Smoke {
        &self.smoke
    }

    /// Whether its day is damp.
    #[must_use]
    pub const fn damp(&self) -> bool {
        self.damp
    }

    /// Whether spruces stand along its road.
    #[must_use]
    pub fn wooded(&self) -> bool {
        !self.timber.trees.is_empty()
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

    /// The sparks over a frame: the wheel throws its flecks, each flies and cools, and one that lands in the grass burning or hot enough lights it.
    fn grind(&mut self) {
        let air = air();
        let wind = self.blaze.wind.x;
        if self.grinding {
            let due = f64::from(self.thrown) < A_SECOND * f64::from(self.frames) * DT.value();
            if due {
                let across = FLECKS.get(usize::try_from(self.thrown).unwrap_or(0) % FLECKS.len()).copied();
                let across = Meters::new(across.unwrap_or(FLECKS[0]));
                let (speed, angle) = (MetersPerSecond::new(LEAVES), libm::atan2(THROWN[1], THROWN[0]));
                let hot = Kelvin::from_celsius(WHITE).unwrap_or(Kelvin::STANDARD_AMBIENT);
                self.sparks.push(Spark::thrown(Metal::Steel, across, (speed, angle), Meters::new(WHEEL), hot));
                self.thrown += 1;
            }
        }
        let mut flying = Vec::new();
        for mut spark in core::mem::take(&mut self.sparks) {
            if spark.step((air, wind), DT) {
                flying.push(spark);
                continue;
            }
            // Its flight is along the way the wheel throws it, from the grinder.
            let away = DVec3::new(THROWN[0], 0.0, 0.0).normalize_or(DVec3::NEG_X);
            let at = GRINDER + away * spark.at[0];
            let wet = self.field.at(at).map_or(1.0, |s| s.moisture);
            if spark.lights(wet) {
                self.field.light(at);
            }
        }
        self.sparks = flying;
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
            self.timber.step(&mut self.field, wind, air(), DT * f64::from(EVERY));
            self.blaze.round = self.field.flames(wind).chain(self.timber.flames(wind)).collect();
            self.most = self.most.max(self.blaze.flux(PERSON));
        }
        self.kindle();
        self.grind();
        self.blaze.step(&mut [], DT);
        let fires = self.blaze.round.iter().copied().chain(self.blaze.flames().map(|(_, f)| f));
        self.smoke.step(fires.map(|f| (f.base, f.plume.heat)), self.blaze.wind, DT);
        // The driver sits where the pickup stands, breathing what the smoke brings into the cab.
        self.cab.step(self.smoke.at(PICKUP + DVec3::Y * SEAT), DT);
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
            grinding: self.grinding,
            sparks: self.sparks.len(),
            trees: (self.timber.trees.iter().filter(|t| t.burns.is_some()).count(), self.timber.started),
            clear: {
                let along = |z: f64| DVec3::new(0.5 * (ROAD[0] + ROAD[1]), 1.2, z);
                self.smoke.lets_through(along(0.0), along(f64::from(u32::try_from(SQUARES[1]).unwrap_or(0))))
            },
            person: (self.blaze.flux(PERSON) / 1e3, self.most / 1e3),
            driver: {
                let (breath, ppm) = self.cab.read();
                (ppm, breath.taken, breath.sees.value(), breath.warned)
            },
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
            DVec3::new(0.25, HOLDS + ROOT, 0.25),
            Pose::at(POLE + DVec3::Y * 0.5 * (HOLDS - ROOT)),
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
        for (k, tree) in self.timber.trees.iter().enumerate() {
            let ([wide, high], base) = (tree.size.map(Meters::value), tree.crown.base.value());
            let up = |foot: f64, tall: f64| Pose {
                position: tree.at + DVec3::Y * (foot + 0.5 * tall),
                rotation: DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2),
            };
            let id = TREES + 5 * k;
            let tall = base + 0.9 * high + ROOT;
            put(id, Part::Trunk, true, DVec3::new(tall, 0.26, 0.26), up(-ROOT, tall));
            // Its needles in three tiers, until they are gone.
            if tree.burns.is_none_or(|s| s.value() > 0.0) {
                for (tier, share) in [(0, 1.0), (1, 0.66), (2, 0.33)] {
                    let foot = base + high / 3.0 * f64::from(tier);
                    let id = id + 1 + usize::try_from(tier).unwrap_or(0);
                    put(
                        id,
                        Part::Needles,
                        true,
                        DVec3::new(0.31 * high, share * wide, share * wide),
                        up(foot, 0.31 * high),
                    );
                }
            }
        }
        for (k, flake) in self.timber.flakes.iter().enumerate() {
            let gone = 1.0 - flake.left.value() / flake.flies.value();
            // It rides the plume up and comes down again.
            let up = DVec3::Y * (4.0 * flake.flies.value() * gone * (1.0 - gone));
            put(FLAKES + k, Part::Flame, true, DVec3::splat(0.12), Pose::at(flake.from.lerp(flake.to, gone) + up));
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
        let crowns = self.timber.trees.iter().enumerate().filter(|(_, t)| t.alight()).map(|(k, _)| TREES + 5 * k + 4);
        for (id, f) in wheels.chain(grass).chain(crowns.zip(self.timber.flames(self.blaze.wind))) {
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
        let mut meadow = Meadow::new(false, false);
        assert!(meadow.light());
        let r = burns(meadow, 200);
        assert!(r.past == (true, false) && r.tyres > 0 && r.front.2 > 0.7);
        assert!((0.5..20.0).contains(&r.person.1), "{:?}", r.person);
        // The driver sitting in the cab breathes the smoke that comes in at the open windows: it carries eight times its
        // soot's weight in carbon monoxide, and what they can see through it is Jin's 3 m for each metre of light it
        // takes. Three minutes of it is foul but not yet dangerous: 50 ppm or so, a thousandth of their blood taken and
        // the far end of the road still in sight. It is a shut room's air, or hours of this, that hurts somebody.
        let (ppm, taken, sees, warned) = r.driver;
        println!("the driver: {ppm:.0} ppm, {taken:.3} % of their blood, {sees:.0} m seen, warned {warned}");
        assert!((10.0..200.0).contains(&ppm) && taken > 0.0 && (10.0..200.0).contains(&sees) && !warned);
    }

    /// With spruces along the road its fire gets over it: their crowns take it and throw it.
    #[test]
    fn spruces_carry_it_over_the_road() {
        let mut meadow = Meadow::new(false, true);
        assert!(meadow.light() && meadow.wooded());
        let r = burns(meadow, 200);
        assert!(r.trees.0 == SPRUCES.len() && r.trees.1 > 0 && r.past == (true, true));
    }

    /// Dry ground passes too little of a fallen wire's current for a fuse to notice, and the grass is alight within a tenth of a second; a protection that cuts it in 50 ms is in time.
    /// The pickup left idling lights the grass under it within a minute or so, and burns first.
    #[test]
    fn a_wire_or_an_exhaust_starts_it() {
        let lit = |start: &dyn Fn(&mut Meadow), seconds: u32| {
            let mut meadow = Meadow::new(false, false);
            start(&mut meadow);
            burns(meadow, seconds)
        };
        let (slow, fast) = (lit(&|m| m.drop_wire(false), 20), lit(&|m| m.drop_wire(true), 5));
        assert!(slow.heat > 1.0 && slow.wire == (true, true) && fast.heat < 1e-9 && fast.wire == (true, false));
        let idles = lit(&|m| m.idles = true, 100);
        assert!(idles.tyres > 0 && idles.front.0 > 38.0);
    }

    /// Somebody grinding a steel post at the meadow's edge lights the grass beside him within a few seconds of starting, and on the damp day as well as the dry one: his sparks are burning metal, not
    /// just hot metal, which is why grinding in the open is stopped on fire-risk days. Nothing is alight before he starts.
    #[test]
    fn a_grinder_lights_the_grass_beside_it() {
        let lit = |damp: bool| {
            let mut meadow = Meadow::new(damp, false);
            meadow.grinding = true;
            burns(meadow, 12)
        };
        let (dry, damp) = (lit(false), lit(true));
        for r in [dry, damp] {
            assert!(r.heat > 0.05 && r.front.0 > GRINDER.x - 4.0 && r.grinding && r.sparks > 0, "{r:?}");
        }
        assert!(dry.heat > damp.heat);
        let quiet = burns(Meadow::new(false, false), 12);
        assert!(quiet.heat < 1e-9 && !quiet.grinding);
    }

    /// A soaked strip keeps it off the pickup, and on a damp day the grass does not light at all.
    #[test]
    fn water_stops_it() {
        let mut meadow = Meadow::new(false, false);
        meadow.soak();
        assert!(meadow.light());
        let r = burns(meadow, 120);
        assert!(r.past == (false, false) && r.tyres == 0 && r.heat < 1e-9);
        assert!(!Meadow::new(true, false).light() || burns(Meadow::new(true, false), 1).heat < 1e-9);
    }
}
