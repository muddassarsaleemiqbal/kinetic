//! A weather scene's world: the weather over the island stepped at 240 Hz (`weather.md` §6, the grid's tick spread
//! over each second's steps) with what it reaches through `kn-couple-weather`: a terrain site whose rain, drying,
//! films and snow it lays each second, a town's grid it strikes, cranes' anemometers it blows on, and places whose
//! ground it is read at. Each side is timed apart, the weather's own share (its step, the seams, the strikes put on
//! the grid) against its budget (§5.2).

use std::time::Instant;

use kn_atmo::wind::ShelterBox;
use kn_atmo::{Air, Cloud, SurfaceWeather};
use kn_couple_weather::drift::{Blow, EVERY, drift};
use kn_couple_weather::{Feed, Gusts, Lie, River, air_weather, cup_wind, ground_weather, outdoors};
use kn_math::{DQuat, DVec3};
use kn_person::physio::thermal::Surroundings;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape};
use kn_units::{Meters, MetersPerSecond, Seconds};
use kn_weather::{Burst, WeatherWorld};
use kn_weather_lightning::{LightningStrikeEvent, Point, Source, Target, TargetKind, strike};

use super::cabs::{Cabs, Driven};
use super::offshore::Offshore;
use super::parked::{HOUR, Parked};
use super::scenario::{real, whole};
use super::town::Town;
use super::yard::{STRETCH, Yard, day};
use crate::Hasher;
use crate::terrain::Site;

mod keep;
mod stands;
pub use keep::round_trip;
pub use stands::Reached;

/// The town's storm flashes this many times as often as the weather's own: a sixty-fourth of the map, it then takes
/// about 20 strikes a minute, `weather.md` §5.1's accelerated storm over Scene D.
const PACE: f64 = 16.0;

/// The seed of the turbulence.
pub(super) const BLOWS: u64 = 0x6057;
/// The seed of a lab's live strikes, apart from the weather's own, and their leaders' start above the target, m.
const LIVE_SEED: u64 = 0x5EED_1A65;
const CLOUD_BASE: f64 = 1_500.0;
/// And its live downburst's strongest wind.
const LIVE_BURST: MetersPerSecond = MetersPerSecond::new(22.0);
/// The largest stones a lab's live hailstorm brings: a severe one's.
const LIVE_HAIL: Meters = Meters::new(0.050);

/// The first of a site's vehicles' numbers among lightning's targets, clear of the town's, and a full-size pickup's roof over
/// the ground, m.
const VEHICLES: u32 = 2_000_000;
const ROOF: f64 = 1.9;

/// Physics steps a second and a 60 fps frame.
const STEPS: u32 = 240;
const PER_FRAME: u32 = 4;

/// One frame's wall time by side, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StormSplit {
    /// The weather's: its step and skip, the seams that carry it to the ground, the air and the grid, and the
    /// strikes put on the grid.
    pub weather: f64,
    /// The terrain site's multibody solve.
    pub physics: f64,
    /// The terrain site's terrain phases, and its vehicles' wind loads.
    pub terrain: f64,
    /// The town's grid and the vehicles' electrics, their networks' solves.
    pub grid: f64,
    /// The boats and helicopters offshore, their loads and their world's solve.
    pub offshore: f64,
}

/// A terrain site under the weather: the site, its feed, and where its rain is read on the map.
pub struct Grounded {
    /// The site.
    pub site: Site,
    feed: Feed,
    gusts: Gusts,
    rain_at: (Meters, Meters),
    cabs: Option<Cabs>,
    /// The buildings on it that its vehicles pass, over its own ground.
    buildings: Vec<ShelterBox>,
}

impl Grounded {
    /// `site` whose terrain's corner (east, south) at the map's south-west corner is `corner`, its rain read at
    /// `rain_at` on the map.
    #[must_use]
    pub fn new(site: Site, corner: (Meters, Meters), rain_at: (Meters, Meters)) -> Self {
        let feed = Feed::new(corner.0, corner.1, kn_weather_surface::Road::default());
        Self { site, feed, gusts: Gusts::new(BLOWS, corner.0, corner.1), rain_at, cabs: None, buildings: Vec::new() }
    }

    /// The same, the wind on `vehicles`' panels, each its body and its outline, m, and `drivers` drivers working their own
    /// pickups' lamps and wipers.
    #[must_use]
    pub fn with_vehicles(self, vehicles: &[(BodyId, DVec3)], drivers: usize) -> Self {
        Self { cabs: Some(Cabs::new(vehicles, drivers)), ..self }
    }

    /// The same with these buildings on it, that take the wind off what stands or drives behind them and that nothing drives through.
    #[must_use]
    pub fn built(mut self, buildings: Vec<ShelterBox>) -> Self {
        for b in &buildings {
            let size = DVec3::new(2.0 * b.half_length.value(), b.height.value(), 2.0 * b.half_width.value());
            let place = Pose::new(b.base + DVec3::Y * (0.5 * size.y), DQuat::from_rotation_y(-b.yaw));
            let _ = self.site.world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::CONCRETE, place));
        }
        self.buildings = buildings;
        self
    }
}

impl Grounded {
    /// Its vehicles as lightning's targets, their roofs over the map's ground, numbered from [`VEHICLES`].
    fn targets<'a>(&'a self, weather: &'a WeatherWorld) -> impl Iterator<Item = Target> + 'a {
        let vehicles = self.cabs.iter().flat_map(|cabs| &cabs.vehicles);
        (VEHICLES..).zip(vehicles).filter_map(|(id, (body, _))| {
            let p = self.site.world.pose(*body)?.position;
            let (east, north) = self.feed.place(Meters::new(p.x), Meters::new(p.z));
            let top = ground_at(weather, (east, north)) + Meters::new(ROOF);
            Some(Target { id, kind: TargetKind::Machine, east, north, top })
        })
    }

    /// `dt` up to `now` of `weather` on its ground, its vehicles standing still.
    fn wait(&mut self, weather: &WeatherWorld, now: Seconds, dt: Seconds) {
        if let Some(over) = ground_weather(weather, now, self.rain_at) {
            self.site.set_weather(over);
        }
        self.site.wait(dt);
        self.feed.lay(weather, now, self.site.terrain_mut());
    }

    /// The flash of `event`, if it went to one of its vehicles: whether it harmed one.
    fn strike(&mut self, event: &LightningStrikeEvent) -> bool {
        let Some((TargetKind::Machine, id)) = event.target else { return false };
        let of = |cabs: &Cabs| cabs.vehicles.get(usize::try_from(id.checked_sub(VEHICLES)?).ok()?).copied();
        let Some(p) = self.cabs.as_ref().and_then(of).and_then(|(body, _)| self.site.world.pose(body)) else {
            return false;
        };
        let at = (Meters::new(p.position.x), Meters::new(p.position.z));
        self.site.strike(at, event.charge, event.channel_seed)
    }

    /// The wind on its vehicles and their drivers' switches for step `step` at `now`, and their networks' step: the two's
    /// wall times, ms.
    fn drive(&mut self, weather: &WeatherWorld, step: u64, now: Seconds) -> (f64, f64) {
        let Some(cabs) = &mut self.cabs else { return (0.0, 0.0) };
        let started = Instant::now();
        let ground = ground_at(weather, self.rain_at);
        // The air's heights are over the sea, the buildings' over their own ground.
        let raised = |b: &ShelterBox| ShelterBox { base: b.base + DVec3::Y * ground.value(), ..*b };
        let shelters: Vec<ShelterBox> = self.buildings.iter().map(raised).collect();
        let mut air = Air { shelters: &shelters, ..still_air() };
        if let Some(sample) = weather.weather(self.rain_at.0, self.rain_at.1) {
            air_weather(&sample, ground).apply(&mut air);
        }
        self.gusts.step(weather, now, self.rain_at);
        self.gusts.apply(&mut air);
        let (world, terrain) = self.site.over();
        cabs.windage.load(world, (&air, terrain), ground, (step, now));
        let loaded = Instant::now();
        cabs.step(step);
        (loaded.duration_since(started).as_secs_f64() * 1e3, loaded.elapsed().as_secs_f64() * 1e3)
    }
}

/// A cup anemometer on a crane's boom tip: where on the map, how far above its ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gauge {
    /// Where it stands, east and north.
    pub at: (Meters, Meters),
    /// Its height above the ground.
    pub height: Meters,
}

/// A weather scene.
pub struct Storm {
    weather: WeatherWorld,
    start: Seconds,
    steps: u64,
    site: Option<Grounded>,
    town: Option<Town>,
    offshore: Option<Offshore>,
    parked: Option<Parked>,
    yard: Option<Yard>,
    river: Option<River>,
    gauges: Vec<Gauge>,
    /// The gusts the gauges stand in, the map's own axes: x east and z south of its south-west corner.
    gusts: Option<Gusts>,
    /// The gauges' last whole-second readings.
    readings: Vec<MetersPerSecond>,
    /// Places whose ground is read each second (W4's parked vehicles and rutted patches).
    probes: Vec<(Meters, Meters)>,
    /// The deepest water and snow the probes last read, kg/m².
    read: (f64, f64),
    /// How long each frame skips, for a time-skip scene (W4).
    skip: Option<Seconds>,
    /// The last frame's strikes, oldest first.
    struck: Vec<LightningStrikeEvent>,
    /// Lightning's targets, their tops above the sea: the town's, which stand still, and with them the site's vehicles as
    /// they stood at the last whole second.
    still: Vec<Target>,
    targets: Vec<Target>,
    /// The site's vehicles a flash has holed a tyre of.
    holed: u32,
}

impl Storm {
    /// The weather `weather` from `start`, reaching nothing yet.
    #[must_use]
    pub fn new(weather: WeatherWorld, start: Seconds) -> Self {
        Self {
            weather,
            start,
            steps: 0,
            site: None,
            town: None,
            offshore: None,
            parked: None,
            yard: None,
            river: None,
            gauges: Vec::new(),
            gusts: None,
            readings: Vec::new(),
            probes: Vec::new(),
            read: (0.0, 0.0),
            skip: None,
            struck: Vec::new(),
            still: Vec::new(),
            targets: Vec::new(),
            holed: 0,
        }
    }

    /// The same, its weather reaching the ground of `site`.
    #[must_use]
    pub fn with_site(mut self, mut site: Grounded) -> Self {
        if let Some(weather) = ground_weather(&self.weather, self.start, site.rain_at) {
            site.site.set_weather(weather);
        }
        self.site = Some(site);
        self.aim();
        self
    }

    /// The same, its lightning striking `town` through `targets` (their tops above the ground, raised here to the
    /// map's heights), its storms at [`PACE`].
    #[must_use]
    pub fn with_town(mut self, (town, targets): (Town, Vec<Target>)) -> Self {
        let raised = |target: Target| Target {
            top: target.top + ground_at(&self.weather, (target.east, target.north)),
            ..target
        };
        self.still = targets.into_iter().map(raised).collect();
        self.weather.set_storm_pace(PACE);
        self.town = Some(town);
        self.aim();
        self
    }

    /// Shows the lightning everything it can strike as it now stands: the town's lines and cranes, and the site's vehicles.
    fn aim(&mut self) {
        self.targets.clone_from(&self.still);
        self.targets.extend(self.site.iter().flat_map(|site| site.targets(&self.weather)));
        self.weather.set_targets(self.targets.clone());
    }

    /// Puts `strikes` on what they went to: the town's grid and the site's vehicles.
    fn land(&mut self, strikes: &[LightningStrikeEvent]) {
        if let Some(town) = &mut self.town {
            town.strike(strikes);
        }
        if let Some(site) = &mut self.site {
            self.holed += strikes.iter().filter(|event| site.strike(event)).fold(0, |n: u32, _| n.saturating_add(1));
        }
    }

    /// Whether lightning's target `id` is one of the site's vehicles, not one of the town's lines or cranes.
    #[must_use]
    pub const fn is_vehicle(id: u32) -> bool {
        id >= VEHICLES
    }

    /// How many of the site's vehicles lightning has left with a holed tyre.
    #[must_use]
    pub const fn holed(&self) -> u32 {
        self.holed
    }

    /// The same, blowing on `scale` times AW6's boats and helicopters off the coast at `at` on the map.
    #[must_use]
    pub fn with_offshore(self, at: (Meters, Meters), scale: u32) -> Self {
        let offshore = Offshore::new(&self.weather, at, scale);
        Self { offshore: Some(offshore), ..self }
    }

    /// The same, a vehicle parked at each of `places`.
    #[must_use]
    pub fn with_parked(self, places: &[(Meters, Meters)]) -> Self {
        Self { parked: Some(Parked::new(places)), ..self }
    }

    /// The same, the lab's yard of parked pickups, a road and a bridge at `at`.
    #[must_use]
    pub fn with_yard(self, at: (Meters, Meters)) -> Self {
        let yard = Yard::new(&self.weather, at, self.now());
        Self { yard: Some(yard), ..self }
    }

    /// The same, `river` running off its land.
    #[must_use]
    pub fn with_river(self, river: River) -> Self {
        Self { river: Some(river), ..self }
    }

    /// The same, read by `gauges`.
    #[must_use]
    pub fn with_gauges(self, gauges: Vec<Gauge>) -> Self {
        let readings = vec![MetersPerSecond::new(0.0); gauges.len()];
        let gusts = Some(Gusts::new(BLOWS, Meters::new(0.0), Meters::new(0.0)));
        Self { gauges, readings, gusts, ..self }
    }

    /// The same, its ground read each second at `probes`.
    #[must_use]
    pub fn with_probes(self, probes: Vec<(Meters, Meters)>) -> Self {
        Self { probes, ..self }
    }

    /// The same, each frame skipping `skip` ahead instead of stepping.
    #[must_use]
    pub fn skipping(self, skip: Seconds) -> Self {
        Self { skip: Some(skip), ..self }
    }

    /// The time now.
    #[must_use]
    pub fn now(&self) -> Seconds {
        Seconds::new(self.start.value() + real(usize::try_from(self.steps).unwrap_or(usize::MAX)) / f64::from(STEPS))
    }

    /// The weather.
    #[must_use]
    pub const fn weather(&self) -> &WeatherWorld {
        &self.weather
    }

    /// What a person out at `at` on the map has stood in for the last minute, in the sun or `shaded` from it.
    #[must_use]
    pub fn outdoors(&self, at: (Meters, Meters), shaded: bool) -> Option<Surroundings> {
        Some(outdoors(&day(&self.weather, at, (self.now(), Seconds::new(60.0)))?, shaded))
    }

    /// The terrain site, if it has one.
    #[must_use]
    pub fn site(&self) -> Option<&Site> {
        self.site.as_ref().map(|g| &g.site)
    }

    /// What the weather has made of each of the site's vehicles, if any drive on it.
    pub fn driven(&self) -> impl Iterator<Item = Driven> + '_ {
        self.site.iter().filter_map(|g| g.cabs.as_ref()).flat_map(Cabs::readings)
    }

    /// The town, if it has one.
    #[must_use]
    pub const fn town(&self) -> Option<&Town> {
        self.town.as_ref()
    }

    /// The boats and helicopters offshore, if it has them.
    #[must_use]
    pub const fn offshore(&self) -> Option<&Offshore> {
        self.offshore.as_ref()
    }

    /// The parked vehicles, if it has them.
    #[must_use]
    pub const fn parked(&self) -> Option<&Parked> {
        self.parked.as_ref()
    }

    /// The yard, if it has one.
    #[must_use]
    pub const fn yard(&self) -> Option<&Yard> {
        self.yard.as_ref()
    }

    /// The river, if it has one.
    #[must_use]
    pub const fn river(&self) -> Option<&River> {
        self.river.as_ref()
    }

    /// The gauges and their last readings.
    pub fn gauges(&self) -> impl Iterator<Item = (&Gauge, MetersPerSecond)> {
        self.gauges.iter().zip(self.readings.iter().copied())
    }

    /// The deepest road water and snow the probes last read, kg/m².
    #[must_use]
    pub const fn probed(&self) -> (f64, f64) {
        self.read
    }

    /// The last frame's strikes, oldest first.
    #[must_use]
    pub fn struck(&self) -> &[LightningStrikeEvent] {
        &self.struck
    }

    /// The town's lines' spans and its cranes and the site's vehicles as lightning targets, their tops above the sea.
    #[must_use]
    pub fn targets(&self) -> &[Target] {
        &self.targets
    }

    /// A lab's live strike on the town or a site's vehicle (`weather.md` §8.2, bench 5): flash `n` of a storm cell standing straight over
    /// target `n` (round the targets), its stroke drawn as the weather draws its own, landing by the same rolling
    /// sphere and put on what it went to as the weather's strikes are. A natural strike lands anywhere under a storm, and
    /// the town is a sixty-fourth of the map, so a watch can pass without one on it. None with nothing to strike.
    pub fn strike_live(&mut self, n: u64) -> Option<LightningStrikeEvent> {
        let count = u64::try_from(self.targets.len()).ok().filter(|c| *c > 0)?;
        let aim = self.targets.get(usize::try_from(n % count).ok()?).copied()?;
        let source = Source {
            seed: LIVE_SEED,
            step: self.steps,
            cell: u64::MAX - n,
            centre: Point { east: aim.east, north: aim.north, height: aim.top + Meters::new(CLOUD_BASE) },
            radius: Meters::new(0.0),
        };
        let weather = &self.weather;
        let event = strike(&source, n, &self.targets, |east, north| ground_at(weather, (east, north)));
        self.land(&[event]);
        self.struck.push(event);
        Some(event)
    }

    /// A lab's live downburst (`weather.md` §8.2, bench 4): one of [`LIVE_BURST`] m/s, twice the median, that fell three minutes
    /// ago 1,250 m west of the first gauge and moves with the wind there, so its ring of strongest wind reaches a gauge in still
    /// air half a minute on. Over a yard (bench 2) it falls now and there, with hail of up to [`LIVE_HAIL`]. Nothing without
    /// a gauge or a yard.
    pub fn let_fall(&mut self) {
        let (place, age, west, hail) = match (self.gauges.first(), &self.yard) {
            (Some(gauge), _) => (gauge.at, 180.0, Meters::new(1_250.0), Meters::ZERO),
            (None, Some(yard)) => (yard.place(), 0.0, Meters::ZERO, LIVE_HAIL),
            (None, None) => return,
        };
        let (east, north) = place;
        let wind = self.weather.weather(east, north).map(|s| s.wind).unwrap_or_default();
        // The hail's shaft passes over the yard as it is worst.
        let ahead = if hail.value() > 0.0 { 150.0 } else { age };
        let back = |speed: MetersPerSecond| Meters::new(speed.value() * ahead);
        self.weather.let_fall(Burst {
            east: east - west - back(wind.east),
            north: north - back(wind.north),
            born: Seconds::new(self.now().value() - age),
            peak: LIVE_BURST,
            moves: (wind.east, wind.north),
            hail,
        });
    }

    /// Someone in the yard's parked pickup tries its window's switch; nothing without a yard.
    pub fn try_window(&mut self) {
        if let Some(yard) = &mut self.yard {
            yard.try_window();
        }
    }

    /// Someone presses the switch of the yard's parked pickup's heated windscreen, or a `branch` comes down on that; nothing without a yard.
    pub fn heat(&mut self, branch: bool) {
        if let Some(yard) = &mut self.yard {
            yard.heat(branch);
        }
    }

    /// Someone lifts the yard's parked pickup's bonnet, or pulls it shut; or, `years` on, its struts are older. Nothing without a yard.
    pub fn try_hood(&mut self, years: bool) {
        if let Some(yard) = &mut self.yard {
            yard.try_hood(years);
        }
    }

    /// Puts new arresters on the town's guarded feeders, or takes every arrester off; nothing without a town.
    pub fn guard_town(&mut self, on: bool) {
        if let Some(town) = &mut self.town {
            town.guard(on);
        }
    }

    /// Strings an earthed wire over the town's lines, or takes it down; nothing without a town.
    pub const fn wire_town(&mut self, on: bool) {
        if let Some(town) = &mut self.town {
            town.shield(on);
        }
    }

    /// Skips the weather `by` ahead at once, its rows over every thread: the site's machines and the town's grid stand still, and the
    /// site's ground, the town's lines, the parked vehicles and the yard stand through every hour and stretch of it.
    pub fn skip_by(&mut self, by: Seconds) {
        let from = self.now().value();
        let to = from + by.value();
        let mut at = from;
        while at < to {
            let each = |s: f64| to.min(((at / s).floor() + 1.0) * s);
            let next = match (&self.yard, &self.river, &self.parked, &self.town) {
                _ if self.site.is_some() => each(STRETCH),
                (Some(_), ..) | (None, Some(_), ..) => each(STRETCH),
                (None, None, None, None) => to,
                _ => each(HOUR),
            };
            self.weather.skip(Seconds::new(next), rayon::current_num_threads());
            if let Some(parked) = &mut self.parked {
                parked.stand(&self.weather, Seconds::new(next), Seconds::new(next - at));
            }
            if let Some(yard) = &mut self.yard {
                yard.stand(&self.weather, Seconds::new(next), (Seconds::new(next - at), false));
            }
            if let Some(river) = &mut self.river {
                river.step(&self.weather, Seconds::new(next), Seconds::new(next - at));
            }
            if let Some(site) = &mut self.site {
                site.wait(&self.weather, Seconds::new(next), Seconds::new(next - at));
            }
            self.weigh(Seconds::new(next - at));
            at = next;
        }
        self.steps = self.steps.saturating_add(whole(by.value() * f64::from(STEPS)));
        self.probe();
    }

    /// One 60 fps frame: four 240 Hz steps, or for a time-skip scene one skip.
    pub fn frame(&mut self) -> StormSplit {
        let mut sum = StormSplit::default();
        self.struck.clear();
        if let Some(skip) = self.skip {
            let started = Instant::now();
            self.skip_by(skip);
            sum.weather = started.elapsed().as_secs_f64() * 1e3;
            return sum;
        }
        for _ in 0..PER_FRAME {
            let s = self.step();
            sum.weather += s.weather;
            sum.physics += s.physics;
            sum.terrain += s.terrain;
            sum.grid += s.grid;
            sum.offshore += s.offshore;
        }
        sum
    }

    /// One 240 Hz step: the weather's slice, each whole second the seams, the strikes on the grid; then the site and
    /// the town.
    pub fn step(&mut self) -> StormSplit {
        let started = Instant::now();
        self.steps += 1;
        let now = self.now();
        self.weather.step(now, STEPS);
        if self.steps.is_multiple_of(u64::from(STEPS)) {
            self.second(now);
        }
        let strikes = self.weather.take_strikes();
        self.land(&strikes);
        self.struck.extend(strikes);
        let mut split = StormSplit { weather: started.elapsed().as_secs_f64() * 1e3, ..StormSplit::default() };
        if let Some(g) = &mut self.site {
            let (wind, networks) = g.drive(&self.weather, self.steps, now);
            let s = g.site.step();
            split.physics = s.physics;
            split.terrain = s.terrain + wind;
            split.grid = networks;
        }
        if let Some(yard) = &mut self.yard {
            yard.turn(Seconds::new(1.0 / f64::from(STEPS)));
        }
        if let Some(town) = &mut self.town {
            split.grid += town.step();
        }
        if let Some(craft) = &mut self.offshore {
            let started = Instant::now();
            craft.step(&self.weather, now);
            split.offshore = started.elapsed().as_secs_f64() * 1e3;
        }
        split
    }

    /// Each whole second: the site's rain and drying and its patches' films and snow, the sea, the gauges, the probes.
    fn second(&mut self, now: Seconds) {
        if let Some(craft) = &mut self.offshore {
            craft.second(&self.weather, self.steps / u64::from(STEPS));
        }
        if let Some(g) = &mut self.site {
            if let Some(weather) = ground_weather(&self.weather, now, g.rain_at) {
                g.site.set_weather(weather);
            }
            g.feed.lay(&self.weather, now, g.site.terrain_mut());
            if let Some(cabs) = &mut g.cabs {
                cabs.stand(&self.weather, now, (&g.site.world, &g.feed));
            }
            let minute = u64::from(STEPS) * 60;
            if self.steps.is_multiple_of(minute)
                && let Some(blow) = Blow::at(&self.weather, g.rain_at.0, g.rain_at.1)
            {
                drift(g.site.terrain_mut(), &blow, EVERY, self.steps / minute);
            }
        }
        if self.site.is_some() {
            self.aim();
        }
        if let Some(yard) = &mut self.yard {
            yard.stand(&self.weather, now, (Seconds::new(1.0), true));
        }
        if let Some(river) = &mut self.river
            && self.steps.is_multiple_of(u64::from(STEPS) * 60)
        {
            river.step(&self.weather, now, Seconds::new(60.0));
        }
        self.weigh(Seconds::new(1.0));
        for (gauge, reading) in self.gauges.iter().zip(self.readings.iter_mut()) {
            let Some(sample) = self.weather.weather(gauge.at.0, gauge.at.1) else { continue };
            let ground = ground_at(&self.weather, gauge.at);
            let mut air = still_air();
            air_weather(&sample, ground).apply(&mut air);
            if let Some(gusts) = &mut self.gusts {
                gusts.step(&self.weather, now, gauge.at);
                gusts.apply(&mut air);
            }
            let up = ground.value() + gauge.height.value();
            *reading = cup_wind(&air, DVec3::new(gauge.at.0.value(), up, -gauge.at.1.value()), &Lie::flat(ground), now);
        }
        self.probe();
    }

    /// `dt` of the weather over the map's middle passes over the town's lines.
    fn weigh(&mut self, dt: Seconds) {
        let grid = self.weather.grid();
        let middle = Meters::new(0.5 * real(grid.size()) * grid.spacing().value());
        if let Some(town) = &mut self.town
            && let Some(sample) = self.weather.weather(middle, middle)
        {
            town.weigh(&sample, dt);
        }
    }

    /// Reads the ground at every probe.
    fn probe(&mut self) {
        let mut read = (0.0_f64, 0.0_f64);
        for &(east, north) in &self.probes {
            if let Some(cover) = self.weather.cover(east, north) {
                read.0 = read.0.max(cover.film.water.value());
                read.1 = read.1.max(cover.snow.water.value());
            }
        }
        self.read = read;
    }

    /// The scene's state hash: the weather's grid, driver and ground, the site's, the town's and the gauges'.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.u64(self.weather.grid().digest());
        h.u64(self.weather.driver().digest());
        for cover in self.weather.covers() {
            for x in [cover.film.water, cover.film.ice, cover.film.salt, cover.snow.water] {
                h.f64(x.value());
            }
        }
        if let Some(g) = &self.site {
            h.u64(g.site.hash());
            if let Some(cabs) = &g.cabs {
                cabs.mix(&mut h);
            }
        }
        if let Some(town) = &self.town {
            town.mix(&mut h);
        }
        if let Some(craft) = &self.offshore {
            craft.mix(&mut h);
        }
        if let Some(parked) = &self.parked {
            parked.mix(&mut h);
        }
        if let Some(yard) = &self.yard {
            yard.mix(&mut h);
        }
        if let Some(river) = &self.river {
            h.f64(river.leaves().value());
            for station in &river.reach().stations {
                h.f64(station.surface.value());
            }
        }
        for r in &self.readings {
            h.f64(r.value());
        }
        h.finish()
    }
}

/// The ground's height in the weather's cell holding `at`.
pub(crate) fn ground_at(weather: &WeatherWorld, at: (Meters, Meters)) -> Meters {
    let grid = weather.grid();
    let size = grid.size();
    let last = real(size.saturating_sub(1));
    let cell = |v: Meters| usize::try_from(whole((v.value() / grid.spacing().value()).clamp(0.0, last))).unwrap_or(0);
    let index = cell(at.1).saturating_mul(size).saturating_add(cell(at.0));
    grid.grounds().get(index).map_or(Meters::new(0.0), |g| g.height)
}

/// Still standard air over open country, for the weather to be laid on.
pub(crate) fn still_air() -> Air<'static> {
    Air {
        weather: SurfaceWeather::STANDARD,
        humidity: 0.5,
        wind10: DVec3::ZERO,
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::new(0.0),
        decks: Default::default(),
        cloud: Cloud::default(),
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    }
}

#[cfg(test)]
mod tests;
