//! The fire yard (`damage-wear.md` §8.2, bench 5's second station): a lorry stands over a leaking diesel line, its four
//! tyres, each at nine bar until the fire has its cords, and its plastic tank round the puddle, and an electric car's pack two metres off. Lit, the leak burns on what it
//! brings; in a wind the flame leans on the wheels and the tank downwind and not on the others. A tank that burns lets its
//! fuel go, and the puddle grows under everything. A pack the fire has warmed enough runs away cell by cell and burns by
//! itself, foam or not.
//!
//! What a hand does: light the leak, turn the wind up or down, stop the leak, spread foam on the puddle, play a jet or a fog on it all, have
//! petrol leak in place of diesel, and chafe a battery lead that hangs over it: each time it touches the frame and lets go it sparks, which
//! petrol lights at and cold diesel does not ([`kn_couple_fire::parting`]).

use kn_couple_fire::{Blaze, Burning, Hosed, PackFire, Puddle, parting};
use kn_couple_traction::{Around, Life};
use kn_fire::{Fuel, Solid, Source, Spill, Stuff, Water};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_storage::cell::Chemistry;
use kn_storage::lithium::cell;
use kn_storage::pack::{Pack, Thermal};
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    Amps, Henries, JoulesPerKelvin, Kelvin, Kilograms, KilogramsPerSecond, KilogramsPerSquareMeterSecond, Seconds,
    SquareMeters, WattsPerKelvin,
};

const DT: Seconds = Seconds::new(1.0 / 60.0);
/// What the cut line lets out, kg/s: a litre a minute.
const LEAK: f64 = 0.014;
/// What a burning tank lets out, kg/s for each square metre of it alight.
const MELTS: f64 = 0.25;
/// The tank's plastic and its fuel, kg.
const TANK: (f64, f64) = (9.0, 160.0);
/// Where the four wheels, the tank and the pack stand, m.
const WHEELS: [[f64; 2]; 4] = [[1.0, -1.7], [1.0, 1.7], [-1.0, -1.7], [-1.0, 1.7]];
const TANK_AT: DVec3 = DVec3::new(1.05, 0.75, 0.0);
const PACK_AT: DVec3 = DVec3::new(3.6, 0.35, 0.0);
/// A lorry's 24 V behind the 50 mΩ of its battery, its lead and the touch, A, and the loop's inductance, H (**estimate**: 1 µH a metre).
const SHORTED: (f64, f64) = (24.0 / 0.05, 4e-6);
/// Where the lead hangs and how often it swings against the frame, frames.
const LEAD_AT: DVec3 = DVec3::new(0.45, 0.9, -0.6);
const SWINGS: u32 = 24;
/// A fire hose's jet and fog, kg/s, and how far round its middle each lands, m.
const HOSE: [(f64, f64); 2] = [(7.0, 1.6), (7.0, 2.8)];
/// The wind's steps and its most, m/s.
const WIND: (f64, f64) = (1.0, 8.0);

/// Where the ids of the wheels and the tank, the pack and the flames start.
const THINGS: usize = 10;
const PACKS: usize = 20;
const FLAMES: usize = 30;
/// Where those of the lead, its spark and the water's strokes start.
const LEAD: usize = 60;
const STROKES: usize = 70;

/// What the yard's readouts show.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct YardReading {
    /// Time since it was built, s.
    pub time: f64,
    /// All the heat it gives, MW.
    pub heat: f64,
    /// The wind across the lorry, m/s.
    pub wind: f64,
    /// The puddle's area, m², and whether it burns.
    pub puddle: (f64, bool),
    /// How many tyres burn, and how many are burnt out.
    pub tyres: (usize, usize),
    /// How many tyres have burst, and how hot the hottest whole one's cords are, °C.
    pub burst: (usize, f64),
    /// Whether the tank burns, and the fuel left in it, kg.
    pub tank: (bool, f64),
    /// How many of the pack's cells have run away, its hottest cell, °C, and what its flame gives, MW.
    pub pack: (usize, f64, f64),
    /// The hydrogen fluoride it has given off, g.
    pub fluoride: f64,
    /// What falls on a person 4 m upwind, kW/m².
    pub person: f64,
    /// Whether the lead touches the frame now.
    pub sparks: bool,
}

/// What a part of the yard is, for its colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// Diesel on the ground.
    Diesel,
    /// Petrol on the ground.
    Petrol,
    /// Water in the air.
    Water,
    /// A battery's lead.
    Lead,
    /// A spark.
    Spark,
    /// Foam on it.
    Foam,
    /// A flame.
    Flame,
    /// Tyre rubber.
    Rubber,
    /// A tank's plastic.
    Plastic,
    /// What is burnt.
    Char,
    /// The pack's case.
    Case,
    /// Engine oil on the ground.
    Oil,
    /// Coolant on the ground.
    Coolant,
    /// The road.
    Road,
    /// A concrete wall.
    Wall,
    /// Dry grass.
    Grass,
    /// Grass that is soaked.
    Soaked,
    /// A farm track's bare earth.
    Track,
    /// A tree's trunk.
    Trunk,
    /// A conifer's needles.
    Needles,
}

/// A part of the yard that its world does not hold: a box, or a cylinder along its own x axis, a metre each way and stretched
/// to `size`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct YardPart {
    /// Which it is, the same from frame to frame.
    pub id: usize,
    /// What it is.
    pub part: Part,
    /// Whether it is round.
    pub round: bool,
    /// Its size, m.
    pub size: DVec3,
    /// Its place.
    pub pose: Pose,
}

/// What the hose does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Played {
    /// Nothing.
    #[default]
    Off,
    /// A jet.
    Jet,
    /// A fog.
    Fog,
}

/// The fire yard.
pub struct FireYard {
    world: World,
    blaze: Blaze,
    packs: [Pack; 1],
    /// The lorry's tyres: their size, and the air and the cords of each.
    tyres: Option<(Generated, [Life; 4])>,
    /// The fuel left in the tank, kg.
    fuel: f64,
    /// Whether the cut line runs.
    pub leaking: bool,
    /// Whether foam is on the puddle.
    pub foamed: bool,
    /// Whether it is petrol that leaks.
    pub petrol: bool,
    /// Whether the battery's lead is chafed through.
    pub chafed: bool,
    /// The water played on it: none, a jet, a fog.
    pub played: Played,
    frames: u32,
}

impl Default for FireYard {
    fn default() -> Self {
        Self::new()
    }
}

/// The lorry's tyres, blown up to their placard pressure.
fn lorry() -> Option<(Generated, [Life; 4])> {
    let size = Generated::from(&Designation::parse("295/80R22.5 152M")?, None)?;
    Some((size, [Life::new(&size, size.placard, Kelvin::STANDARD_AMBIENT); 4]))
}

/// A 20 kWh pack of 96 cells at 20 °C.
fn pack() -> Pack {
    let thermal = Thermal {
        heat_capacity: JoulesPerKelvin::new(1_000.0),
        adjacent: WattsPerKelvin::new(1.5),
        cooling: WattsPerKelvin::new(0.1),
        coolant: Kelvin::STANDARD_AMBIENT,
    };
    Pack::new(cell(Chemistry::Nmc, 55.0), 96, thermal)
}

impl FireYard {
    /// The yard with its leak just cut and nothing alight, in a wind of 3 m/s.
    #[must_use]
    pub fn new() -> Self {
        let mut world = World::new(Settings::default());
        let slab = Shape::cuboid(DVec3::new(14.0, 0.4, 9.0));
        let chassis = Shape::cuboid(DVec3::new(0.9, 0.25, 6.0));
        let body = Shape::cuboid(DVec3::new(2.3, 1.6, 4.2));
        for (shape, material, at) in [
            (slab, Material::CONCRETE, DVec3::Y * -0.2),
            (chassis, Material::STEEL, DVec3::Y * 1.15),
            (body, Material::ALUMINIUM, DVec3::new(0.0, 2.1, 0.9)),
        ] {
            let _ = world.add_body(&BodyDesc::fixed(shape, material, Pose::at(at)));
        }
        let ambient = Kelvin::STANDARD_AMBIENT;
        let mut blaze = Blaze::windy(DVec3::X * 3.0);
        blaze.puddles.push(Puddle::new(DVec3::Y * 0.01, Spill::new(Fuel::DIESEL, None)));
        let tyre = Solid::new(Stuff::RUBBER, Kilograms::new(40.0), SquareMeters::new(2.5), ambient);
        blaze.things = WHEELS.map(|[x, z]| Burning::new(DVec3::new(x, 0.5, z), tyre)).to_vec();
        let tank = Solid::new(Stuff::PLASTIC, Kilograms::new(TANK.0), SquareMeters::new(1.8), ambient);
        blaze.things.push(Burning::new(TANK_AT, tank));
        blaze.packs.push(PackFire::new(PACK_AT, 3.0, 0.5));
        Self {
            world,
            blaze,
            packs: [pack()],
            tyres: lorry(),
            fuel: TANK.1,
            leaking: true,
            foamed: false,
            petrol: false,
            chafed: false,
            played: Played::Off,
            frames: 0,
        }
    }

    /// The world, to draw: the ground and the lorry.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Holds a flame to the puddle.
    pub fn light(&mut self) {
        let flame = Source::Surface(Kelvin::from_celsius(900.0).unwrap_or(Kelvin::STANDARD_AMBIENT));
        self.blaze.offer(flame, DVec3::ZERO, 0.2);
    }

    /// Has the other fuel leak, on clean ground.
    pub fn change_fuel(&mut self) {
        self.petrol = !self.petrol;
        let fuel = if self.petrol { Fuel::PETROL } else { Fuel::DIESEL };
        if let Some(p) = self.blaze.puddles.first_mut() {
            *p = Puddle::new(p.at, Spill::new(fuel, None));
        }
    }

    /// Turns the hose on: a jet, then a fog, then off again.
    pub fn play(&mut self) {
        self.played = match self.played {
            Played::Off => Played::Jet,
            Played::Jet => Played::Fog,
            Played::Fog => Played::Off,
        };
        let [jet, fog] = HOSE;
        let lands = |(flow, wide): (f64, f64), fog: bool| Hosed {
            at: (DVec3::ZERO, wide),
            water: Water {
                rate: KilogramsPerSquareMeterSecond::new(flow / (core::f64::consts::PI * wide * wide)),
                fog,
            },
        };
        self.blaze.hosed = match self.played {
            Played::Off => None,
            Played::Jet => Some(lands(jet, false)),
            Played::Fog => Some(lands(fog, true)),
        };
    }

    /// How far the chafed lead has swung from the frame, 0 touching it to 1.
    fn swung(&self) -> f64 {
        let part = f64::from(self.frames % SWINGS) / f64::from(SWINGS);
        if self.chafed { kn_math::det::sin(core::f64::consts::PI * part) } else { 1.0 }
    }

    /// The wind a step stronger or weaker.
    pub fn blow(&mut self, stronger: bool) {
        let (step, most) = WIND;
        let by = if stronger { step } else { -step };
        self.blaze.wind.x = (self.blaze.wind.x + by).clamp(-most, most);
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        // The tank lets its fuel go by how much of it burns, and what is left once it has burned away.
        let open = |s: &Solid| if s.mass.value() > 0.0 { s.alight().value() } else { s.face.value() };
        let alight = self.blaze.things.last().map_or(0.0, |t| open(&t.solid));
        let runs = if self.fuel > 0.0 { MELTS * alight } else { 0.0 };
        let cut = if self.leaking && self.fuel > 0.0 { LEAK } else { 0.0 };
        self.fuel = (self.fuel - (runs + cut) * DT.value()).max(0.0);
        if let Some(p) = self.blaze.puddles.first_mut() {
            p.leak = KilogramsPerSecond::new(runs + cut);
            p.foam = if self.foamed { 1.0 } else { 0.0 };
        }
        for pack in &mut self.packs {
            pack.advance(Amps::ZERO, DT);
        }
        if self.chafed && self.frames.is_multiple_of(SWINGS) {
            let (amps, loops) = SHORTED;
            let spark = parting(Amps::new(amps), Henries::new(loops), self.blaze.air);
            // Its sparks fall on what lies under it.
            self.blaze.offer(spark, LEAD_AT.with_y(0.0), 0.3);
        }
        self.blaze.step(&mut self.packs, DT);
        if let Some((size, lives)) = &mut self.tyres {
            for (life, burning) in lives.iter_mut().zip(&self.blaze.things) {
                life.set_around(Around { flame: burning.flux, ..*life.around() });
                life.waits(size, DT);
            }
        }
        self.frames += 1;
    }

    /// What the readouts show.
    #[must_use]
    pub fn reading(&self) -> YardReading {
        let b = &self.blaze;
        let (tyres, tank) = b.things.split_at(WHEELS.len().min(b.things.len()));
        let burnt = |t: &&Burning| t.solid.mass.value() <= 0.0;
        let hottest = self.packs.iter().flat_map(|p| p.temperatures()).copied().fold(0.0, f64::max);
        let lives = self.tyres.iter().flat_map(|(_, lives)| lives);
        let cords = |l: &Life| l.scorched().unwrap_or(l.temperatures().carcass).to_celsius();
        let own = b.flames().find(|(k, _)| *k == b.puddles.len() + b.things.len());
        YardReading {
            time: f64::from(self.frames) * DT.value(),
            heat: b.heat().value() / 1e6,
            wind: b.wind.x,
            puddle: b.puddles.first().map_or((0.0, false), |p| (p.spill.area().value(), p.burning)),
            tyres: (tyres.iter().filter(|t| t.solid.burns()).count(), tyres.iter().filter(burnt).count()),
            burst: (
                lives.clone().filter(|l| l.has_burst()).count(),
                lives.filter(|l| !l.has_burst()).map(cords).fold(0.0, f64::max),
            ),
            tank: (tank.iter().any(|t| t.solid.burns()), self.fuel),
            pack: (
                b.packs.iter().map(PackFire::gone).sum(),
                hottest - 273.15,
                own.map_or(0.0, |(_, f)| f.plume.heat.value() / 1e6),
            ),
            fluoride: b.packs.iter().map(|p| 1e3 * p.venting.fluoride.value()).sum(),
            sparks: self.chafed && self.frames % SWINGS < 2,
            person: b.flux(DVec3::new(-4.0 * b.wind.x.signum(), 1.0, 0.0)) / 1e3,
        }
    }

    /// Everything the world does not hold, the puddle, the wheels, the tank, the pack and
    /// the flames.
    #[must_use]
    pub fn parts(&self) -> Vec<YardPart> {
        let b = &self.blaze;
        let mut out = Vec::new();
        let mut put = |id, part, round, size, pose| out.push(YardPart { id, part, round, size, pose });
        let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        for (k, p) in b.puddles.iter().enumerate() {
            let wide = 2.0 * libm::sqrt(p.spill.area().value() / core::f64::consts::PI);
            let part = match (p.foam > 0.0, self.petrol) {
                (true, _) => Part::Foam,
                (false, true) => Part::Petrol,
                (false, false) => Part::Diesel,
            };
            let thick = if p.foam > 0.0 { 0.08 } else { 0.012 };
            put(k, part, true, DVec3::new(thick, wide, wide), Pose { position: p.at, rotation: up });
        }
        for (k, t) in b.things.iter().enumerate() {
            let burnt = t.solid.mass.value() <= 0.0;
            if k < WHEELS.len() {
                let part = if burnt { Part::Char } else { Part::Rubber };
                // A burst one is down on its rim.
                let flat = self.tyres.as_ref().and_then(|(_, l)| l.get(k)).is_some_and(Life::has_burst);
                let (tall, down) = if flat { (0.75, 0.125) } else { (1.0, 0.0) };
                put(THINGS + k, part, true, DVec3::new(0.3, tall, tall), Pose::at(t.at - DVec3::Y * down));
            } else if !burnt {
                put(THINGS + k, Part::Plastic, false, DVec3::new(0.5, 0.6, 1.2), Pose::at(t.at));
            }
        }
        for (k, p) in b.packs.iter().enumerate() {
            let part = if p.gone() > 0 { Part::Char } else { Part::Case };
            put(PACKS + k, part, false, DVec3::new(1.2, 0.2, 1.8), Pose::at(p.at));
        }
        self.lead_and_hose(&mut put);
        for (k, f) in b.flames() {
            let along = f.tip() - f.base;
            let long = along.length().max(0.2);
            let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::Y));
            let wide = f.plume.diameter.clamp(0.1, 4.0);
            let pose = Pose { position: f.base + along * 0.5, rotation: turn };
            put(FLAMES + k, Part::Flame, true, DVec3::new(long, wide, wide), pose);
        }
        out
    }
}

impl FireYard {
    /// The chafed lead beside the frame, its spark as it parts, and the water that is played.
    fn lead_and_hose(&self, put: &mut impl FnMut(usize, Part, bool, DVec3, Pose)) {
        if self.chafed {
            let away = DVec3::X * (0.12 * self.swung() + 0.03);
            put(LEAD, Part::Lead, false, DVec3::new(0.04, 0.5, 0.04), Pose::at(LEAD_AT + away + DVec3::Y * 0.2));
            if self.reading().sparks {
                put(LEAD + 1, Part::Spark, false, DVec3::splat(0.09), Pose::at(LEAD_AT + DVec3::X * 0.04));
            }
        }
        let wide = match self.played {
            Played::Off => return,
            Played::Jet => 0.5,
            Played::Fog => 2.2,
        };
        // Strokes from the nozzle, 6 m off and 1.2 m up, falling round the middle.
        let nozzle = DVec3::new(-5.5, 1.2, 2.5);
        for k in 0_u8..9 {
            let turn = core::f64::consts::TAU * f64::from(k) / 9.0;
            let round = DVec3::new(kn_math::det::cos(turn), 0.0, kn_math::det::sin(turn))
                * wide
                * if k % 3 == 0 { 0.4 } else { 1.0 };
            // They move along it, so that it is seen to flow.
            let part = (f64::from(self.frames % 20) / 20.0 + f64::from(k) / 9.0).rem_euclid(1.0);
            let end = round + DVec3::Y * 0.05;
            let at = nozzle.lerp(end, part) + DVec3::Y * (2.4 * part * (1.0 - part));
            let way = (end - nozzle + DVec3::Y * (2.4 * (1.0 - 2.0 * part))).normalize_or(DVec3::X);
            let pose = Pose { position: at, rotation: DQuat::from_rotation_arc(DVec3::X, way) };
            put(STROKES + usize::from(k), Part::Water, false, DVec3::new(0.7, 0.05, 0.05), pose);
        }
    }
}

#[cfg(test)]
mod tests;
