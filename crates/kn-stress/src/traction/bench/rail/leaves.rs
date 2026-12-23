//! The train through the leaves (`rail.md` §3; Arias-Cuevas et al. 2010; Lewis et al. 2011), on a November morning
//! under a storm's rain: the weather wets the whole line and has dropped a day's leaves on it from the wood beside it,
//! the wheels scrub what lies there as they pass, and the locomotive's sanders lay sand before its bogies.

use kn_align::Piece;
use kn_couple_traction::Sander;
use kn_couple_weather::{Rails, Wood};
use kn_math::DVec3;
use kn_physics::{BodyId, Drive, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeId, Film, Heading, Network};
use kn_units::{Kilograms, KilogramsPerSecond, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Seconds};
use kn_weather::WeatherWorld;

use super::stock::{Stock, level};
use crate::traction::train::consist::couple;
use crate::traction::train::profile::{RADIUS, table};
use crate::traction::train::vehicle::{LOCOMOTIVE, Laid, WAGON, add};
use crate::weather::scenario::{SPACING, Scenario};

/// The track's length, m, and where the leaves lie on it.
const TRACK: f64 = 6_000.0;
const LEAVES: [f64; 2] = [250.0, 850.0];
/// The locomotive's middle at the start, m, and the train's speed, m/s.
const START: f64 = 200.0;
const SPEED: f64 = 10.0;
/// Wagons behind it.
const WAGONS: u32 = 4;
/// The tractive effort a notch asks for, N, the notches, and the power its motors give at most, W: a 3.2 MW six-axle
/// locomotive's 320 kN.
const NOTCH: f64 = 40e3;
const NOTCHES: u8 = 8;
const POWER: f64 = 3.2e6;
/// What a sander's nozzle blows, kg/s, the middle of `rail.md` §3.1's 0.5 to 1.5 kg a minute, and its box's sand, kg.
const BLOWN: f64 = 1.0 / 60.0;
const BOX: f64 = 100.0;
/// The map's side, weather cells, and where along it the track starts, m.
const MAP: usize = 16;
const WEST: f64 = 1_000.0;
/// How thick the wood sheds ([`Wood::shed`]): a day of it leaves a twentieth of the rail bare.
const SHED: f64 = 3.0;
/// A day, s, and the physics steps a second.
const DAY: f64 = 86_400.0;
const RATE: u32 = 240;

/// What the train shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// The train's speed, m/s, and how far its locomotive has come along the track, m.
    pub speed: f64,
    /// The locomotive's middle along the track, m.
    pub along: f64,
    /// The tractive effort its motors turn the wheels with, and what its wheels get from the rail, N.
    pub asked: f64,
    /// What the rail gives its wheels.
    pub got: f64,
    /// The effort got over the weight on its wheels.
    pub adhesion: f64,
    /// How much faster than the train its fastest wheel's rim turns, m/s.
    pub slip: f64,
    /// What lies on the head under its second wheelset, on all the sand its leading one had, and the state of it that has
    /// the most say.
    pub film: Film,
    /// That state.
    pub head: Railhead,
    /// Whether it is sanding.
    pub sanding: bool,
}

/// The storm over the line.
struct Sky {
    weather: WeatherWorld,
    rails: Rails,
    now: f64,
}

impl Sky {
    /// The autumn storm over a line that has stood under its leaves since yesterday.
    fn new(network: &mut Network, edge: EdgeId) -> Option<Self> {
        let start = Scenario::StormFront.start();
        let weather = Scenario::StormFront.world(MAP, 1);
        let mut rails = Rails::new();
        let north = 0.5 * SPACING * f64::from(u32::try_from(MAP).ok()?);
        let place = |[x, _, z]: [Meters; 3]| (x + Meters::new(WEST), Meters::new(north) - z);
        if !rails.keep((network, edge), &weather, place) {
            return None;
        }
        rails.step(network, &weather, start - Seconds::new(DAY));
        rails.plant(Wood { edge, along: LEAVES.map(Meters::new), shed: SHED });
        rails.step(network, &weather, start);
        let mut sky = Self { weather, rails, now: start.value() };
        // The minute before the train comes.
        (0..60).for_each(|_| sky.step(network, 1.0, 1));
        Some(sky)
    }

    /// A step of `dt`, of `rate` a second: the weather goes on, and each second it lays its rain on the line.
    fn step(&mut self, network: &mut Network, dt: f64, rate: u32) {
        let before = libm::floor(self.now);
        self.now += dt;
        self.weather.step(Seconds::new(self.now), rate);
        let second = libm::floor(self.now);
        if second > before {
            self.rails.step(network, &self.weather, Seconds::new(second));
        }
    }
}

/// The locomotive and its wagons.
pub struct Leaves {
    stock: Stock,
    edge: EdgeId,
    /// The storm, or a dry line but for its leaves.
    sky: Option<Box<Sky>>,
    /// The driver's notch.
    notch: u8,
    /// The sanders before the locomotive's two bogies.
    sanders: [Sander; 2],
    /// Whether they run.
    pub sanding: bool,
    asked: f64,
}

/// The state of a head that has the most say under `film`: sand's 0.25 over its share against the leaves' 0.05 or the
/// water's 0.2 over the rest.
fn state(film: Film) -> Railhead {
    if film.leaves > 0.5 {
        if film.sand > 1.0 / 6.0 { Railhead::Sanded } else { Railhead::Leaves }
    } else if film.water > 0.5 && film.sand > 4.0 / 9.0 {
        Railhead::Sanded
    } else if film.water > 0.5 {
        Railhead::Wet
    } else {
        Railhead::Dry
    }
}

impl Leaves {
    /// The train on wet track before the leaves, its driver in notch 5. `None` if it cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut leaves = Self::with(WAGONS)?;
        leaves.rain().then_some(leaves)
    }

    /// Sets the storm over it. False where it could not be.
    pub(super) fn rain(&mut self) -> bool {
        self.sky = Sky::new(&mut self.stock.network, self.edge).map(Box::new);
        self.sky.is_some()
    }

    /// Where the leaves lie along the track, m.
    #[must_use]
    pub const fn lying() -> [f64; 2] {
        LEAVES
    }

    /// The locomotive with `wagons` behind it, on a line that is dry but for its leaves.
    pub(super) fn with(wagons: u32) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let edge = level(&mut network, (0.0, 0.0, 0.0), &[Piece::Line { length: Meters::new(TRACK) }])?;
        let lift = table.at(Meters::new(0.0)).lift.value();
        let mut world = World::new(Settings::default());
        let mut designs = vec![LOCOMOTIVE];
        designs.extend((0..wagons).map(|_| WAGON));
        let (mut vehicles, mut mid, mut last) = (Vec::new(), START, LOCOMOTIVE.length);
        for d in &designs {
            mid -= 0.5 * (last + d.length);
            last = d.length;
            let laid = Laid { network: &network, edge, mid: mid + LOCOMOTIVE.length, speed: SPEED, lift };
            vehicles.push(add(&mut world, d, &laid)?);
        }
        let couplers = couple(&mut world, &vehicles, &designs)?;
        let mut stock = Stock::new(world, network, table, vehicles);
        stock.couplers = couplers;
        stock.network.keep_heads(edge);
        if let Some(heads) = stock.network.heads_mut(edge) {
            // Up to the last stretch that begins before the leaves' end.
            heads.lay(Meters::new(LEAVES[0]), Meters::new(LEAVES[1] - 1.0), |_, film| film.leaves = 1.0);
        }
        let sander = Sander { sand: Kilograms::new(BOX), rate: KilogramsPerSecond::new(BLOWN), open: false };
        Some(Self { stock, edge, sky: None, notch: 5, sanders: [sander; 2], sanding: false, asked: 0.0 })
    }

    /// The driver's notch, 0 to 8.
    #[must_use]
    pub const fn notch(&self) -> u8 {
        self.notch
    }

    /// A notch more or less.
    pub fn set_notch(&mut self, more: bool) {
        self.notch = if more { (self.notch + 1).min(NOTCHES) } else { self.notch.saturating_sub(1) };
    }

    /// One step. True at the track's end, where it must be started again.
    pub fn step(&mut self) -> bool {
        self.drive();
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        let dt = self.stock.world.settings().step;
        if let Some(sky) = &mut self.sky {
            sky.step(&mut self.stock.network, dt.value(), RATE);
        }
        let Stock { network, vehicles, .. } = &mut self.stock;
        let bogies = vehicles.first().map(|v| v.sets.chunks(v.sets.len().div_ceil(2).max(1))).into_iter().flatten();
        for (sander, bogie) in self.sanders.iter_mut().zip(bogies) {
            let Some(lead) = bogie.first() else { continue };
            sander.open = self.sanding;
            // The train runs along the track's stations.
            sander.step(network, (lead, lead.cursor().heading == Heading::Up), dt);
        }
        self.stock.sets().next().is_none_or(|s| s.cursor().station.value() > TRACK - START)
    }

    /// Sets each of the locomotive's motors: its sixth of the notch's effort at the rim, no more than its sixth of the
    /// power at the speed its own wheels turn.
    fn drive(&mut self) {
        let Some(loco) = self.stock.vehicles.first() else { return };
        let each = 1.0 / f64::from(2 * LOCOMOTIVE.axles);
        let mut asked = 0.0;
        for s in &loco.sets {
            let spin = self.stock.world.velocity(s.axle().body).map_or(0.0, |v| v.1.length());
            let rim = spin * RADIUS;
            let most = if rim > 0.1 { POWER * each / rim } else { f64::INFINITY };
            let force = (NOTCH * f64::from(self.notch) * each).min(most);
            asked += force;
            // Rolling forward turns a wheelset back about its axle.
            let torque = NewtonMeters::new(-force * RADIUS);
            let drive = Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(0.0) };
            self.stock.world.set_joint_drive(s.axle().hinge, drive);
        }
        self.asked = asked;
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let speed = self.stock.front().1.value();
        let (mut got, mut load, mut slip) = (0.0, 0.0, 0.0_f64);
        let sets = self.stock.vehicles.first().map(|v| v.sets.as_slice()).unwrap_or_default();
        for s in sets {
            got += s.forces().iter().map(|[along, _]| along.value()).sum::<f64>();
            load += s.loads().iter().map(|l| l.value()).sum::<f64>();
            let spin = self.stock.world.velocity(s.axle().body).map_or(0.0, |v| v.1.length());
            slip = slip.max(spin * RADIUS - speed);
        }
        let lead = sets.first().map_or(0.0, |s| s.cursor().station.value());
        let next = sets.get(1).map_or(Meters::new(lead), |s| s.cursor().station);
        let film = self.stock.network.heads(self.edge).map_or(Film::default(), |h| h.at(next));
        Reading {
            speed,
            along: lead,
            asked: self.asked,
            got,
            adhesion: if load > 0.0 { got / load } else { 0.0 },
            slip,
            film,
            head: state(film),
            sanding: self.sanding,
        }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.stock.world
    }

    /// Its wheelsets' bodies, to draw their wheels.
    #[must_use]
    pub fn axles(&self) -> Vec<BodyId> {
        self.stock.axles()
    }

    /// The locomotive's wheelsets, each driven by a motor of its own.
    #[must_use]
    pub fn driven(&self) -> Vec<BodyId> {
        let sets = self.stock.vehicles.first().map(|v| v.sets.as_slice()).unwrap_or_default();
        sets.iter().map(|s| s.axle().body).collect()
    }

    /// The track, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.stock.network
    }

    /// Where the locomotive is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}
