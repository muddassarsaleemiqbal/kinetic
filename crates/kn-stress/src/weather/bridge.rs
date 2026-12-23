//! The weather lab's bridge in the frost (`weather.md` §8.2, bench 3; `weather-radiation.md` §3.2): 160 m of road, 40 m of it on
//! a bridge's deck over a cutting, through an evening's rain, a night down to −8 °C and the thaw next noon on low ground in
//! a hard winter. The ground's warmth clears the road while the deck, air on both its faces, still has its ice
//! ([`kn_couple_weather::Spans`]). A pickup that brakes on the road then, as a driver comfortably does, runs on to the deck
//! and slides. On the other road the same pickup went over it in the night with a spreader on its bed
//! ([`kn_couple_weather::Gritter`]), and it stops as it would have on the road.

use kn_couple_traction::Decks;
use kn_couple_weather::gritter::Gritted;
use kn_couple_weather::{Feed, Gritter, Spans};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Drive, Material, Pose, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{CellPos, MacroCell, MacroMap, MacroTile, PATCH_CELLS, PatchKey, SnowCover, Strata};
use kn_units::{
    Kelvin, Kilograms, KilogramsPerSquareMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Seconds,
};
use kn_weather::{Globe, WeatherWorld};
use kn_weather_surface::Road;
use kn_weather_synoptic::{Calendar, Ground, Settings as Weathers};

use crate::terrain::steering::{Aim, stanley};
use crate::traction::mixed::PICKUP;
use crate::traction::rolling::{Rolling, standing};

/// The road's length and width and its middle across it, m; where the deck lies along it, how thick it is and how far down
/// the cutting under it goes, mm.
const LONG: f64 = 160.0;
const WIDE: f64 = 8.0;
const MIDDLE: f64 = 4.0;
const DECK: [f64; 2] = [60.0, 100.0];
const THICK: f64 = 0.3;
const CUTTING: i32 = -5_000;
/// The night: five minutes at a time from the fourth day's noon, the gritter out at ten at night, the evening's rain
/// over and frozen (before it, the rain would wash the salt off).
const NOON: f64 = 84.0 * 3_600.0;
const TICK: f64 = 300.0;
const GRITS: u32 = 120;
/// The latest the thaw is waited for, ticks: a day and a half.
const LATEST: u32 = 432;
/// The ice under which the road counts as clear, and over which it had frozen, kg/m².
const CLEAR: f64 = 1e-3;
const FROZE: f64 = 0.3;
/// The spreader: a 6 m band at 20 g/m² before a hard frost, 500 kg of salt on the bed, its disc 3 m behind the pickup's middle.
const BAND: Meters = Meters::new(6.0);
const RATE: KilogramsPerSquareMeter = KilogramsPerSquareMeter::new(0.02);
const HOPPER: Kilograms = Kilograms::new(500.0);
const BEHIND: f64 = 3.0;
/// Its disc: its radius, thickness and height over the road, m.
const DISC: [f64; 3] = [0.25, 0.04, 0.5];
/// How fast it goes on the ice, m/s (25 km/h), where it starts and where it stops spreading and brakes, m along the road.
const SPREADS: f64 = 7.0;
const RUN: [f64; 2] = [5.0, 125.0];
/// The pickup next noon: where it starts and how fast it comes, m/s (50 km/h), where its brakes go on, and how hard, m/s²: the
/// comfortable stop road design takes (AASHTO, *A Policy on Geometric Design of Highways and Streets*, 2018, §3.2.2).
const FROM: f64 = 5.0;
const SPEED: f64 = 50.0 / 3.6;
const BRAKES: f64 = 45.0;
const HARD: f64 = 3.4;
/// Each driven wheel's hold on its speed, N·m·s/rad, as the mixed scene's hub motors have it.
const MOTOR: f64 = 5.0e3;
/// The depth of water or ice at which asphalt looks all wet or all white, nm.
const SEEN: f64 = 3e5;
/// Below this it stands, m/s.
const STANDS: f64 = 0.02;
/// 240 Hz steps a beat.
const PER_BEAT: u32 = 4;

/// What goes on on the road.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Crossing {
    /// The gritter goes over it at night.
    Gritting,
    /// The rest of the night passes.
    Night,
    /// The pickup drives over it next noon.
    Driving,
    /// It has stopped, or run off the end.
    Stood,
}

/// The pickup's cab and the bin of salt on its bed, m.
pub(super) const CAB: DVec3 = DVec3::new(1.9, 0.75, 1.7);
const BIN: DVec3 = DVec3::new(1.4, 0.7, 1.4);

/// What a part of a vehicle on the road is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Seen {
    /// Its body.
    Body,
    /// Its cab.
    Cab,
    /// A wheel on its tyre.
    Wheel,
    /// The gritter's bin of salt.
    Hopper,
    /// The disc that throws the salt.
    Disc,
}

/// The road with a bridge in it.
pub struct Bridge {
    world: World,
    terrain: Terrain,
    weather: WeatherWorld,
    feed: Feed,
    spans: Spans,
    decks: Decks,
    deck: BodyId,
    /// What the gritter spreads with, where there is one.
    gritter: Option<Gritter>,
    /// The gritter, where there is one, then the pickup.
    rigs: Vec<Rolling>,
    /// How far the gritter's disc has turned, rad.
    disc: f64,
    ticks: u32,
    /// Whether the night has frozen the road.
    froze: bool,
    /// The bare road's temperature, ice and water.
    surface: Option<(Kelvin, [KilogramsPerSquareMeter; 2])>,
    doing: Crossing,
}

/// How the pickup gets on.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Run {
    /// Its middle, m along and across the road.
    pub at: [f64; 2],
    /// Its speed, m/s.
    pub speed: f64,
}

impl Bridge {
    /// The road's length and width, and where the deck lies along it, m.
    pub const LONG: f64 = LONG;
    /// That width.
    pub const WIDE: f64 = WIDE;
    /// That deck.
    pub const DECK: [f64; 2] = DECK;
    /// Where the pickup's brakes go on, m along it.
    pub const BRAKES: f64 = BRAKES;

    /// The road at ten at night, to be `gritted` or not; none where a part cannot be built.
    #[must_use]
    pub fn new(gritted: bool) -> Option<Self> {
        let ground = Ground { height: Meters::new(50.0), coast: Meters::new(60_000.0) };
        let settings = Weathers { calendar: Calendar { season_days: 20.0 }, ..Weathers::default() };
        let weather = WeatherWorld::new(settings, Globe::default(), 4, Meters::new(8_000.0), vec![ground; 16]);
        let feed = Feed::new(Meters::new(-12_000.0), Meters::new(12_000.0), Road::default());
        let mut world = World::new(Settings::default());
        let size = DVec3::new(DECK[1] - DECK[0], THICK, WIDE);
        let place = Pose::at(DVec3::new(0.5 * (DECK[0] + DECK[1]), -0.5 * THICK, MIDDLE));
        let deck = world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::CONCRETE, place)).ok()?;
        // The wheels stand on it by their tyres' rows, not their rims.
        world.set_group(deck, GROUP);
        let mut decks = Decks::default();
        decks.add(deck);
        let gritter = gritted.then(|| Gritter::new(RATE, BAND, HOPPER));
        let rigs = if gritted { vec![vehicle(&mut world, RUN[0], SPREADS)?] } else { Vec::new() };
        let mut road = Self {
            world,
            terrain: land(),
            weather,
            feed,
            spans: Spans::new(vec![deck]),
            decks,
            deck,
            gritter,
            rigs,
            disc: 0.0,
            ticks: 0,
            froze: false,
            surface: None,
            doing: if gritted { Crossing::Gritting } else { Crossing::Night },
        };
        for _ in 0..=GRITS {
            road.wait();
        }
        Some(road)
    }

    /// A tick of the weather over it.
    fn wait(&mut self) {
        let now = Seconds::new(NOON + TICK * f64::from(self.ticks));
        self.weather.skip(now, 1);
        self.feed.lay(&self.weather, now, &mut self.terrain);
        // The road is kept ploughed: what snow the night brings is off it.
        self.terrain.lay_weather(|key, patch| {
            let origin = key.origin();
            for (dx, dz) in (0..PATCH_CELLS).flat_map(|dx| (0..PATCH_CELLS).map(move |dz| (dx, dz))) {
                patch.set_snow(CellPos::new(origin.x + dx, origin.z + dz), SnowCover::default());
            }
        });
        self.spans.lay(&self.weather, &mut self.feed, &mut self.world);
        self.ticks += 1;
        let (east, north) = self.feed.place(Meters::new(0.0), Meters::new(MIDDLE));
        self.surface = self
            .feed
            .roads()
            .at(&self.weather, east, north)
            .map(|at| (at.road.temperature(), [at.road.film().ice + at.road.frost(), at.road.film().water]));
    }

    /// What goes on on it.
    #[must_use]
    pub const fn doing(&self) -> Crossing {
        self.doing
    }

    /// Hours since noon of the day before.
    #[must_use]
    pub fn hours(&self) -> f64 {
        f64::from(self.ticks.saturating_sub(1)) * TICK / 3_600.0
    }

    /// The bare road's own temperature, and the ice and water on it, as the weather was last laid.
    #[must_use]
    pub const fn surface(&self) -> Option<(Kelvin, [KilogramsPerSquareMeter; 2])> {
        self.surface
    }

    /// The shares of the road under water and under ice as they are seen: those of the ground's film where the pickup starts.
    #[must_use]
    pub fn shares(&self) -> [f64; 2] {
        let film = self.terrain.world().patch(PatchKey::of(CellPos::new(0, 0))).map(|patch| patch.road());
        film.map_or([0.0; 2], |f| [f.water_nm, f.ice_nm].map(|nm| (f64::from(nm) / SEEN).min(1.0)))
    }

    /// The shares of the bridge's deck under water and under ice.
    #[must_use]
    pub fn deck(&self) -> [f64; 2] {
        self.world.film(self.deck).map_or([0.0; 2], |f| [f.wet, f.iced])
    }

    /// The salt left in the gritter's hopper.
    #[must_use]
    pub fn hopper(&self) -> Option<Kilograms> {
        self.gritter.map(|g| g.hopper)
    }

    /// How the vehicle on it gets on: the gritter, then the pickup.
    #[must_use]
    pub fn run(&self) -> Option<Run> {
        let rig = self.rigs.last()?;
        let (pose, (v, _)) = (self.world.pose(rig.body)?, self.world.velocity(rig.body)?);
        Some(Run { at: [pose.position.x, pose.position.z], speed: v.dot(pose.rotation * DVec3::X) })
    }

    /// What is seen on it, each where it stands: each vehicle's body, its cab and its four wheels, and on the gritter its hopper
    /// and its disc.
    #[must_use]
    pub fn seen(&self) -> Vec<(Seen, Shape, Pose)> {
        let mut out = Vec::new();
        for (n, rig) in self.rigs.iter().enumerate() {
            let Some(body) = self.world.pose(rig.body) else { continue };
            let on = |at: DVec3| Pose { position: body.transform_point(at), rotation: body.rotation };
            let [hull, cab] = shell(body);
            out.extend([hull, cab]);
            if n == 0 && self.gritter.is_some() {
                out.push((Seen::Hopper, Shape::cuboid(BIN), on(DVec3::new(-1.4, 0.5 * (PICKUP.body.y + BIN.y), 0.0))));
                let [radius, thick, height] = DISC;
                let shape = Shape::Cylinder { half_length: Meters::new(0.5 * thick), radius: Meters::new(radius) };
                let at = on(DVec3::X * -BEHIND).position;
                // A cylinder lies along its own `x`: stood up, it turns about the world's `y`.
                let turned = DQuat::from_rotation_y(self.disc) * DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
                out.push((Seen::Disc, shape, Pose::new(DVec3::new(at.x, height, at.z), turned)));
            }
            out.extend(wheels(&self.world, rig));
        }
        out
    }

    /// One 60 Hz beat: the vehicles' four steps, or five minutes of the night.
    pub fn beat(&mut self) {
        match self.doing {
            Crossing::Stood => {}
            Crossing::Night => {
                self.wait();
                let ice = self.surface.map_or(0.0, |(_, [ice, _])| ice.value());
                self.froze |= ice > FROZE;
                if self.froze && ice < CLEAR || self.ticks >= LATEST {
                    self.rigs.extend(vehicle(&mut self.world, FROM, SPEED));
                    self.doing = Crossing::Driving;
                }
            }
            Crossing::Gritting | Crossing::Driving => {
                let doing = self.doing;
                for _ in 0..PER_BEAT {
                    if self.doing == doing {
                        self.step();
                    }
                }
            }
        }
    }

    /// One step of the vehicles.
    fn step(&mut self) {
        let laid = self.decks.look(&self.world);
        let gritting = self.doing == Crossing::Gritting;
        let last = self.rigs.len().saturating_sub(1);
        for (n, rig) in self.rigs.iter_mut().enumerate() {
            let asked = match (gritting, n == last) {
                (true, _) if along(&self.world, rig) < RUN[1] => Asked::Speed(SPREADS),
                (false, true) if along(&self.world, rig) < BRAKES => Asked::Coast,
                _ => Asked::Brake(HARD),
            };
            drive(&mut self.world, rig, asked);
            rig.prepare_over(&mut self.world, self.terrain.world(), &laid);
        }
        self.world.step();
        let mut commits = Vec::new();
        for rig in &mut self.rigs {
            rig.commits(&self.world, self.terrain.world(), &mut commits);
        }
        let h = self.world.settings().step;
        if !commits.is_empty() {
            let _ = self.terrain.step(commits, &Weather::default(), h);
        }
        let run = self.run().unwrap_or_default();
        if gritting && run.at[0] < RUN[1] {
            self.spread(Meters::new(run.speed * h.value()));
        }
        if run.speed < STANDS || run.at[0] > LONG {
            self.doing = if gritting { Crossing::Night } else { Crossing::Stood };
        }
    }

    /// The gritter spreads over the road it has just gone, `moved` of it.
    fn spread(&mut self, moved: Meters) {
        let pose = self.rigs.first().and_then(|rig| self.world.pose(rig.body));
        let (Some(gritter), Some(pose)) = (&mut self.gritter, pose) else { return };
        let under = pose.transform_point(DVec3::X * -BEHIND);
        let at = (DVec3::new(under.x, 0.0, under.z), pose.rotation * DVec3::Z);
        let Self { weather, feed, spans, world, disc, .. } = self;
        let [radius, _, height] = DISC.map(Meters::new);
        *disc += gritter.spins(radius, height).value() * world.settings().step.value();
        let _ = gritter.go(moved, at, &mut Gritted { weather, feed, spans, world });
    }
}

/// A pickup's body at `body` and its cab on it.
fn shell(body: Pose) -> [(Seen, Shape, Pose); 2] {
    let cab = body.transform_point(DVec3::new(0.3, 0.5 * (PICKUP.body.y + CAB.y), 0.0));
    let cab = Pose { position: cab, ..body };
    [(Seen::Body, Shape::cuboid(PICKUP.body), body), (Seen::Cab, Shape::cuboid(CAB), cab)]
}

/// Its four wheels.
fn wheels(world: &World, rig: &Rolling) -> Vec<(Seen, Shape, Pose)> {
    let across = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
    let wide = PICKUP.tyre().map_or(Meters::new(0.25), |t| t.width);
    let read = |wheel: &crate::traction::rolling::Wheel| {
        let shape = Shape::Cylinder { half_length: wide * 0.5, radius: Meters::new(wheel.radius) };
        world.pose(wheel.body).map(|p| (Seen::Wheel, shape, Pose { rotation: p.rotation * across, ..p }))
    };
    rig.wheels.iter().filter_map(read).collect()
}

/// All of a pickup that is seen.
pub(super) fn parts(world: &World, rig: &Rolling) -> Vec<(Seen, Shape, Pose)> {
    let body = world.pose(rig.body).map(shell);
    body.into_iter().flatten().chain(wheels(world, rig)).collect()
}

/// What a vehicle's driver asks of it.
#[derive(Clone, Copy, Debug)]
pub(super) enum Asked {
    /// Its foot is off everything.
    Coast,
    /// To go at so much, m/s.
    Speed(f64),
    /// To slow by so much, m/s².
    Brake(f64),
}

/// The collision group of the vehicles and the deck: they stand on it by their tyres' rows, not on their rims.
pub(super) const GROUP: u32 = 1;

/// A pickup going at `speed` on the road, its middle `along` it.
fn vehicle(world: &mut World, along: f64, speed: f64) -> Option<Rolling> {
    let pose = standing((along, MIDDLE), PICKUP.height()?, 0.0);
    Rolling::new(world, GROUP, &PICKUP, (pose, speed))
}

/// How far along the road a vehicle's middle is, m; past its end where it is gone.
fn along(world: &World, rig: &Rolling) -> f64 {
    world.pose(rig.body).map_or(LONG, |p| p.position.x)
}

/// Steers a vehicle along the road's middle and turns or brakes its wheels as `asked`.
fn drive(world: &mut World, rig: &mut Rolling, asked: Asked) {
    drive_on(world, rig, asked, MIDDLE);
}

/// The same along another line, so far across, m.
pub(super) fn drive_on(world: &mut World, rig: &mut Rolling, asked: Asked, across: f64) {
    let Some(pose) = world.pose(rig.body) else { return };
    let ahead = pose.transform_point(DVec3::X * PICKUP.axles[1]).x;
    let (angle, _) = stanley(pose, PICKUP.axles, Aim { x: ahead, z: across, heading: 0.0, turn: 0.0 }, SPREADS);
    let _ = rig.steer(world, &PICKUP, angle);
    let (rate, damping) = match asked {
        Asked::Speed(v) => (v, MOTOR),
        Asked::Coast | Asked::Brake(_) => (0.0, 0.0),
    };
    for wheel in &rig.wheels {
        let torque = NewtonMeters::new(-damping * rate / wheel.radius);
        world.set_joint_drive(wheel.hub, Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(damping) });
    }
    rig.brake(PICKUP.mass, if let Asked::Brake(by) = asked { by } else { 0.0 });
}

/// Asphalt with a cutting across it under the deck.
fn land() -> Terrain {
    let mut map = MacroMap::flat(0, Strata::new(&[]));
    let mut tile = MacroTile::filled(MacroCell::default());
    // Macro nodes are 2 m apart; the cutting's sides rise to the shelves the deck's ends lie on.
    for i in (0..128_i32).filter(|&i| (DECK[0] + 3.0..DECK[1] - 3.0).contains(&(2.0 * f64::from(i)))) {
        for j in 0..128 {
            if let Some(cell) = tile.cell_mut(i64::from(i), j) {
                cell.elevation_mm = CUTTING;
            }
        }
    }
    map.set_tile(0, 0, tile);
    let mut terrain = Terrain::new(map);
    let patches =
        |metres: f64| (0..64_i64).take_while(move |&n| f64::from(i32::try_from(n).unwrap_or(0)) * 4.0 < metres);
    for (x, z) in patches(LONG).flat_map(|x| patches(WIDE).map(move |z| (x, z))) {
        terrain.make(PatchKey::of(CellPos::new(x * PATCH_CELLS, z * PATCH_CELLS)));
    }
    terrain
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a road's run came to.
    #[derive(Debug, Default)]
    struct Came {
        /// The speed at which the pickup's brakes went on, m/s, and how far on it stood, m.
        from: f64,
        took: f64,
        /// How hard it slowed with all its wheels on the deck, m/s².
        slowed: f64,
        /// The least load on a tyre once it had settled, N.
        least: f64,
        /// The shares of the deck under water and ice, and the salt the gritter spread, kg.
        deck: [f64; 2],
        salt: f64,
    }

    /// A road's run, until its pickup stands.
    fn run(gritted: bool) -> Came {
        let mut road = Bridge::new(gritted).unwrap();
        let mut came = Came { least: f64::MAX, ..Came::default() };
        let (mut first, mut last) = (None, None);
        while road.doing() != Crossing::Stood && road.ticks < LATEST {
            road.beat();
            let Some(run) = road.run().filter(|_| road.doing() != Crossing::Night) else { continue };
            let [x, z] = run.at;
            assert!((z - MIDDLE).abs() < 0.1, "{run:?}");
            // Built on its tyres' free radius it bounces over its first metres.
            if x > 30.0 {
                let loads = road.rigs.last().unwrap().tyres.iter().map(|t| t.tyre().load().value());
                came.least = loads.fold(came.least, f64::min);
            }
            if road.doing() == Crossing::Driving && x < BRAKES {
                came.from = run.speed;
            }
            if road.doing() == Crossing::Driving && x > DECK[0] + 3.0 && run.speed > 1.0 {
                first = first.or(Some((x, run.speed)));
                last = Some((x, run.speed));
            }
        }
        let ((a, u), (b, v)) = (first.unwrap(), last.unwrap());
        came.slowed = (u * u - v * v) / (2.0 * (b - a));
        came.took = road.run().unwrap().at[0] - BRAKES;
        came.deck = road.deck();
        came.salt = road.hopper().map_or(0.0, |left| (HOPPER - left).value());
        let (skin, [ice, _]) = road.surface().unwrap();
        println!("{gritted}: {came:.3?} at {:.2} h, the road at {:.2} °C", road.hours(), skin.to_celsius());
        assert!(ice.value() < CLEAR && skin.value() > 273.15 && road.doing() == Crossing::Stood);
        came
    }

    /// Late next morning the road is clear and the bare deck still ice, its thaw just begun. On the gritted road the pickup stops at the 3.4 m/s² asked of it, `v² / 2 a`
    /// on from its brakes, the bridge and all; on the bare one its wheels lock on the ice, where rubber has a tenth of its
    /// weight to hold by, and it goes on three quarters as far again. The gritter spread 20 g on each square metre of its 6 m by 120 m; and
    /// no tyre left the road going on to the deck or off it.
    #[test]
    fn a_pickup_slides_on_the_bridge_that_was_not_gritted() {
        let (bare, salted) = (run(false), run(true));
        let hand = salted.from * salted.from / (2.0 * HARD);
        assert!((salted.took / hand - 1.0).abs() < 0.03 && (salted.slowed / HARD - 1.0).abs() < 0.03, "{hand} m");
        assert!((0.85..1.35).contains(&bare.slowed) && bare.took > 1.6 * salted.took, "{bare:?}");
        assert!(bare.deck[1] > 0.95 && salted.deck[1] < 0.01 && salted.deck[0] > 0.9);
        assert!((salted.salt / (0.02 * 6.0 * 120.0) - 1.0).abs() < 0.01, "{} kg", salted.salt);
        assert!(bare.least > 1_500.0 && salted.least > 1_500.0, "{} N, {} N", bare.least, salted.least);
    }
}
