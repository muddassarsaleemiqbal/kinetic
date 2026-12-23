//! The weather lab's snowed-up pickups and shed (`weather-precip.md` §2.3, bench 3): 30 kg of snow a square metre fall on them in a night at −8 °C ([`kn_couple_weather::Laden`]). In the morning three
//! pickups pull away with it on their cabs. The first stops gently, and it stays. The second brakes hard, and it slides over the bonnet onto the road ahead. The third's heater has run for a quarter of an
//! hour: the snow floats on what that melted, and stays behind as it pulls away. On the shed's steel roof the evening's wet snow froze on, so all that falls on it stays there, at 25°, until the
//! sun at noon thaws it. Then 1.2 t come down on the pickup that is parked under the eaves.
//!
//! Each of the three has its windscreen cleared before it pulls away. The second's roof snow comes over the bonnet onto that glass
//! ([`kn_couple_weather::Screen::covers`]) and leaves the driver nothing to see through: a blade cannot shift a heap like that, and it has
//! to be scraped off.
//!
//! Two light carports stand by the shed ([`carport`]). One is swept in the night. The other's post bends under the snow before morning, and it comes down on the car under it.
//!
//! Five minutes go by in a beat while nothing drives or falls.

mod carport;

use core::f64::consts::FRAC_PI_2;

use kn_couple_weather::screen::Meets;
use kn_couple_weather::{Laden, Pad, Screen, Shed};
use kn_math::det;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{CellPos, MacroMap, PATCH_CELLS, PatchKey, Strata};
use kn_units::{
    Kelvin, Kilograms, KilogramsPerCubicMeter, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals,
    Radians, Seconds, WattsPerSquareMeter,
};
use kn_weather_radiation::ground::Surroundings;
use kn_weather_surface::Blanket;
use kn_weather_synoptic::PrecipKind;

use super::bridge::{Asked, CAB, GROUP, Seen, drive_on};
use crate::traction::mixed::PICKUP;
use crate::traction::rolling::{Rolling, standing};
use carport::Carport;

/// The yard's length and width, m, and the three lanes along it.
const LONG: f64 = 88.0;
const WIDE: f64 = 28.0;
const LANES: [f64; 3] = [3.0, 8.0, 13.0];
/// The night: how long it snows, h, how much, as water, kg/m² an hour, and at what temperature, K.
const NIGHT: f64 = 10.0;
const SNOWS: f64 = 3.0;
const COLD: f64 = 265.15;
/// A beat of waiting, s.
const TICK: f64 = 300.0;
/// What the third's heater gives its roof, W/m², and for how long before they go, s.
const HEATER: f64 = 60.0;
const IDLES: f64 = 900.0;
/// What the shed's roof gives the snow through the night and at noon, W/m².
const ROOF: [f64; 2] = [-15.0, 40.0];
/// The hours from the night's end to noon.
const NOON: f64 = 5.0;
/// Where the pickups start and brake, m, how quickly they pull away, m/s², to what speed, m/s, and how hard each brakes, m/s²: comfortably (AASHTO 2018, §3.2.2), and as for a child on the road.
const FROM: f64 = 5.0;
const BRAKES: f64 = 40.0;
const PULLS: f64 = 2.0;
const SPEED: f64 = 40.0 / 3.6;
const HARD: [f64; 3] = [3.4, 7.0, 3.4];
/// The shed's roof: its length, down its slope, m, its slope, and the height of its eaves and where they are, m.
const SHED: [f64; 2] = [8.0, 5.0];
const STEEP: f64 = 25.0;
const EAVES: [f64; 2] = [3.0, 21.0];
const ALONG: f64 = 60.0;
/// The parked pickups' middles, m: under the shed's eaves and under the first carport.
const PARKED: [[f64; 2]; 2] = [[60.0, 19.6], [16.0, 25.0]];
/// The carports' posts, m, and the hour of the night at which the second is swept.
const POSTS: [[f64; 2]; 2] = [[16.0, 26.6], [30.0, 26.6]];
const SWEPT: f64 = 5.0;
/// A carport that leans further than this is coming down, rad.
const DOWN: f64 = 0.1;
/// How far a pickup's windscreen leans back from upright, rad, as bench 2's.
const RAKE: Radians = Radians::new(0.96);
/// The Stefan-Boltzmann constant, W/(m²·K⁴), what a clear night's sky sends back of what the air at its temperature would, and the air's
/// vapour pressure at −8 °C and nine tenths saturated, Pa.
const STEFAN: f64 = 5.670_374_419e-8;
const SKY: f64 = 0.75;
const VAPOUR: f64 = 0.9 * 310.0;

/// Its cab stands so far forward of its middle, m.
const FORWARD: f64 = 0.3;
/// What a cab weighs for its size, kg/m³: 120 kg of sheet and glass.
const HOLLOW: f64 = 50.0;
/// Snow's friction on what it falls on (estimate).
const SNOW: f64 = 0.3;
/// The air's density at −8 °C, kg/m³.
const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.33);
/// Below this it stands, m/s; the 240 Hz steps a beat; and the longest a drive takes, beats.
const STANDS: f64 = 0.02;
const PER_BEAT: u32 = 4;
const LONGEST: u32 = 60 * 30;

/// What goes on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Morning {
    /// It snows.
    Snowing,
    /// The pickups drive off and stop.
    Driving,
    /// The day warms the roof.
    Thawing,
    /// Its snow comes down.
    Falling,
    /// All of it lies.
    Over,
}

/// The yard.
pub struct Snowed {
    world: World,
    terrain: Terrain,
    /// The three that drive, then the two that are parked.
    rigs: Vec<Rolling>,
    /// The snow on each one's cab, and on the shed.
    cabs: Vec<Laden>,
    /// The windscreen of each one that drives.
    glass: Vec<Screen>,
    roof: Laden,
    ports: Vec<Carport>,
    /// When the first carport came down, h.
    down: Option<f64>,
    /// What has come off: the snow as a body, from which it came (the shed after the last cab, then the carports), and its size, m.
    fallen: Vec<(BodyId, usize, DVec3)>,
    doing: Morning,
    /// The time since it began to snow, h, and the beats of what drives.
    hours: f64,
    beats: u32,
}

/// Where the yard's snow is: what lies on each of its roofs, and what of it came off.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lies {
    /// What is still on it.
    pub on: Kilograms,
    /// How much of the road its driver can see through the windscreen, 0 to 1; 1 where it has none.
    pub sees: f64,
    /// Whether some of it came off.
    pub off: bool,
    /// How hard it may be braked before it slides, m/s².
    pub bears: f64,
}

impl Snowed {
    /// The yard's length and width, m.
    pub const SIZE: [f64; 2] = [LONG, WIDE];

    /// The yard as it begins to snow; none where a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
        let patches =
            |metres: f64| (0..64_i64).take_while(move |&n| f64::from(i32::try_from(n).unwrap_or(0)) * 4.0 < metres);
        for (x, z) in patches(LONG).flat_map(|x| patches(WIDE).map(move |z| (x, z))) {
            terrain.make(PatchKey::of(CellPos::new(x * PATCH_CELLS, z * PATCH_CELLS)));
        }
        let ground = DVec3::new(LONG, 1.0, WIDE);
        let floor = Pose::at(DVec3::new(0.5 * LONG, -0.5, 0.5 * WIDE));
        let floor = world.add_body(&BodyDesc::fixed(Shape::cuboid(ground), Material::CONCRETE, floor)).ok()?;
        world.set_group(floor, GROUP);
        let ports = POSTS.map(|at| Carport::new(&mut world, floor, at));
        let ports = ports.into_iter().collect::<Option<Vec<_>>>()?;
        let height = PICKUP.height()?;
        let mut rigs = Vec::new();
        for (along, across) in LANES.map(|z| (FROM, z)).into_iter().chain(PARKED.map(Into::into)) {
            rigs.push(Rolling::new(&mut world, GROUP, &PICKUP, (standing((along, across), height, 0.0), 0.0))?);
        }
        for rig in &rigs {
            top(&mut world, rig)?;
        }
        let cab = Pad {
            centre: DVec3::new(FORWARD, 0.5 * PICKUP.body.y + CAB.y, 0.0),
            turn: DQuat::IDENTITY,
            size: [CAB.x, CAB.z].map(Meters::new),
        };
        let cabs = rigs.iter().map(|rig| Laden::new(rig.body, cab)).collect();
        // The roof falls towards the lanes: its own `x` runs down it.
        let turn = DQuat::from_rotation_y(FRAC_PI_2) * DQuat::from_rotation_z(-STEEP.to_radians());
        let [long, down] = SHED;
        let half = turn * DVec3::X * (0.5 * down);
        let middle = DVec3::new(ALONG, EAVES[0], EAVES[1]) - half;
        let sheet = DVec3::new(down, 0.05, long);
        let sheet = world.add_body(&BodyDesc::fixed(Shape::cuboid(sheet), Material::STEEL, Pose::new(middle, turn)));
        let pad = Pad { centre: DVec3::Y * 0.025, turn: DQuat::IDENTITY, size: [down, long].map(Meters::new) };
        let mut roof = Laden::new(sheet.ok()?, pad);
        roof.snow.frozen = true;
        let (fallen, doing) = (Vec::new(), Morning::Snowing);
        let air = Kelvin::new(COLD).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let glass = LANES.iter().map(|_| Screen::new(RAKE, air)).collect();
        Some(Self { world, terrain, rigs, cabs, glass, roof, ports, down: None, fallen, doing, hours: 0.0, beats: 0 })
    }

    /// The world, to draw what fell.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// What goes on.
    #[must_use]
    pub const fn doing(&self) -> Morning {
        self.doing
    }

    /// The hours since it began to snow.
    #[must_use]
    pub const fn hours(&self) -> f64 {
        self.hours
    }

    /// Every sheet with snow on it: the cabs, the shed and the carports.
    fn sheets(&self) -> impl Iterator<Item = &Laden> + '_ {
        self.cabs.iter().chain([&self.roof]).chain(self.ports.iter().map(|port| &port.roof))
    }

    /// When the carport that nobody swept came down, h after it began to snow.
    #[must_use]
    pub const fn down(&self) -> Option<f64> {
        self.down
    }

    /// The carports' roofs and posts: how big and where.
    #[must_use]
    pub fn ports(&self) -> Vec<(DVec3, Pose)> {
        self.ports.iter().flat_map(|port| port.parts(&self.world)).collect()
    }

    /// The snow of each pickup in turn, the parked ones last, then the shed's and the carports'.
    #[must_use]
    pub fn lies(&self) -> Vec<Lies> {
        let read = |(n, on): (usize, &Laden)| Lies {
            on: on.mass(),
            off: self.fallen.iter().any(|(_, from, _)| *from == n),
            bears: on.snow.bears().value(),
            sees: self.glass.get(n).map_or(1.0, Screen::clear),
        };
        self.sheets().enumerate().map(read).collect()
    }

    /// The snow to draw: how big and where, first what still lies on the cabs, the shed and the carports, each in its place or none, and then what came off.
    #[must_use]
    pub fn snow(&self) -> Vec<Option<(DVec3, Pose)>> {
        let on = self.sheets().map(|laden| laden.lies(&self.world));
        on.chain(self.fallen.iter().map(|(body, _, size)| Some((*size, self.world.pose(*body)?)))).collect()
    }

    /// The shed's roof sheet: how big and where.
    #[must_use]
    pub fn sheet(&self) -> Option<(DVec3, Pose)> {
        let [long, down] = SHED;
        Some((DVec3::new(down, 0.05, long), self.world.pose(self.roof.body())?))
    }

    /// The pickups' parts, as the bridges' are seen.
    #[must_use]
    pub fn seen(&self) -> Vec<(Seen, Shape, Pose)> {
        self.rigs.iter().flat_map(|rig| super::bridge::parts(&self.world, rig)).collect()
    }

    /// How fast the pickups go, m/s.
    #[must_use]
    pub fn speeds(&self) -> Vec<MetersPerSecond> {
        let read = |rig: &Rolling| self.world.velocity(rig.body).map_or(0.0, |(v, _)| v.length());
        self.rigs.iter().map(|rig| MetersPerSecond::new(read(rig))).collect()
    }

    /// One 60 Hz beat.
    pub fn beat(&mut self) {
        match self.doing {
            Morning::Over => {}
            Morning::Snowing if self.ports.iter().any(|port| port.moves(&self.world)) => {
                (0..PER_BEAT).for_each(|_| self.step());
                let leans = self.ports.first().map_or(0.0, |port| port.leans(&self.world));
                self.down = self.down.or((leans > DOWN).then_some(self.hours));
            }
            Morning::Snowing => {
                self.snows();
                if self.hours >= NIGHT {
                    let floats = Seconds::new(IDLES);
                    if let Some(third) = self.cabs.get_mut(2) {
                        third.snow.step(WattsPerSquareMeter::new(HEATER), floats);
                    }
                    // Each driver clears the glass before pulling away, and the third's demister has been blowing on it.
                    let cold = Kelvin::new(COLD).unwrap_or(Kelvin::STANDARD_AMBIENT);
                    let warm = Kelvin::new(COLD + 25.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
                    for (n, glass) in self.glass.iter_mut().enumerate() {
                        glass.scrape();
                        glass.set_cab(if n == 2 { warm } else { cold }, n == 2);
                    }
                    self.doing = Morning::Driving;
                }
            }
            Morning::Thawing => {
                self.hours += TICK / 3_600.0;
                let night = self.hours < NIGHT + NOON;
                let [cold, sun] = ROOF;
                let heat = WattsPerSquareMeter::new(if night { cold } else { sun });
                self.roof.snow.step(heat, Seconds::new(TICK));
                self.step();
                if self.fallen.iter().any(|(_, from, _)| *from == self.cabs.len()) || self.roof.slid() != DVec3::ZERO {
                    (self.doing, self.beats) = (Morning::Falling, 0);
                }
            }
            Morning::Driving | Morning::Falling => {
                (0..PER_BEAT).for_each(|_| self.step());
                self.beats += 1;
                let still = self.speeds().iter().all(|v| v.value() < STANDS) && self.beats > 60;
                let lies = self.fallen.iter().all(|(body, ..)| {
                    self.world.velocity(*body).is_none_or(|(v, w)| v.length() + w.length() < 10.0 * STANDS)
                });
                let slides = self.doing == Morning::Falling && self.roof.mass().value() > 0.0;
                if still && lies && !slides || self.beats > LONGEST {
                    self.beats = 0;
                    self.doing = if self.doing == Morning::Driving { Morning::Thawing } else { Morning::Over };
                }
            }
        }
    }

    /// Five minutes of the night.
    fn snows(&mut self) {
        let dt = Seconds::new(TICK);
        let air = Kelvin::new(COLD).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let rate = KilogramsPerSquareMeterSecond::new(SNOWS / 3_600.0);
        self.roof.snow.fall(rate, air, dt);
        self.roof.snow.step(WattsPerSquareMeter::new(ROOF[0]), dt);
        for cab in &mut self.cabs {
            cab.snow.fall(rate, air, dt);
            cab.snow.step(WattsPerSquareMeter::new(0.0), dt);
        }
        for glass in &mut self.glass {
            glass.set_cab(air, false);
            glass.step(&under(rate, air, 0.0), dt);
        }
        let swept = self.hours < SWEPT && self.hours + TICK / 3_600.0 >= SWEPT;
        for (n, port) in self.ports.iter_mut().enumerate() {
            port.roof.snow.fall(rate, air, dt);
            port.roof.snow.step(WattsPerSquareMeter::new(0.0), dt);
            if swept && n > 0 {
                port.roof.snow = Blanket::default();
            }
        }
        self.hours += TICK / 3_600.0;
        self.step();
    }

    /// One step of all that stands and drives in the yard.
    fn step(&mut self) {
        let h = self.world.settings().step;
        let air = Kelvin::new(COLD).unwrap_or(Kelvin::STANDARD_AMBIENT);
        for (n, rig) in self.rigs.iter_mut().enumerate() {
            let along = self.world.pose(rig.body).map_or(LONG, |p| p.position.x);
            let asked = match (LANES.get(n), HARD.get(n)) {
                (Some(_), Some(_)) if self.doing == Morning::Driving && along < BRAKES => {
                    let time = f64::from(self.beats) / 60.0;
                    Asked::Speed((PULLS * time).min(SPEED))
                }
                (Some(_), Some(by)) if self.doing == Morning::Driving => Asked::Brake(*by),
                _ => Asked::Brake(HARD[0]),
            };
            drive_on(&mut self.world, rig, asked, across(n));
            rig.prepare(&mut self.world, self.terrain.world());
        }
        let last = self.cabs.len();
        let ports = self.ports.iter_mut().map(|port| &mut port.roof);
        for (n, laden) in self.cabs.iter_mut().chain([&mut self.roof]).chain(ports).enumerate() {
            let past = if n < last { self.rigs.get(n) } else { None };
            let past = past.and_then(|rig| self.world.velocity(rig.body)).map_or(0.0, |(v, _)| v.length());
            laden.blows(MetersPerSecond::new(past), air, AIR, h);
            let lying = laden.snow.pack.water;
            // How far it had slid before this step: letting go wipes the sheet's own record of it.
            let slid = laden.slid().x;
            let shed = laden.ride(&mut self.world);
            // Snow that goes forward off a cab passes over that pickup's windscreen and lies on it.
            let over = shed.is_some() && n < last && slid > 0.0;
            if let Some(glass) = self.glass.get_mut(n).filter(|_| over) {
                glass.covers(lying);
            }
            if let Some(shed) = shed {
                let body = self.world.add_body(&lets_go(&shed));
                self.fallen.extend(body.ok().map(|body| (body, n, shed.size)));
            }
        }
        let still = KilogramsPerSquareMeterSecond::new(0.0);
        for (n, glass) in self.glass.iter_mut().enumerate() {
            let speed = self.rigs.get(n).and_then(|rig| self.world.velocity(rig.body));
            glass.step(&under(still, air, speed.map_or(0.0, |(v, _)| v.length())), h);
        }
        self.world.step();
        let mut commits = Vec::new();
        for rig in &mut self.rigs {
            rig.commits(&self.world, self.terrain.world(), &mut commits);
        }
        if !commits.is_empty() {
            let _ = self.terrain.step(commits, &Weather::default(), h);
        }
    }
}

/// Puts a pickup's cab on it as a body of its own, so that what falls on it lies on that: none where the world refuses it.
fn top(world: &mut World, rig: &Rolling) -> Option<()> {
    let on = DVec3::new(FORWARD, 0.5 * (PICKUP.body.y + CAB.y), 0.0);
    let body = world.pose(rig.body)?;
    let made = Material { density: KilogramsPerCubicMeter::new(HOLLOW), ..Material::ALUMINIUM };
    let at = Pose { position: body.transform_point(on), ..body };
    let cab = world.add_body(&BodyDesc::dynamic(Shape::cuboid(CAB), made, at)).ok()?;
    world.set_group(cab, GROUP);
    world.add_joint(rig.body, cab, &JointDesc::new(JointKind::Fixed, on, DVec3::ZERO, DVec3::X)).ok().map(|_| ())
}

/// The night's weather at a windscreen: dry snow at `rate` falling out of a clear sky at `air`, met at `speed`.
fn under(rate: KilogramsPerSquareMeterSecond, air: Kelvin, speed: f64) -> Meets {
    let around = Surroundings {
        sunlight: WattsPerSquareMeter::new(0.0),
        longwave: WattsPerSquareMeter::new(STEFAN * det::pow(air.value(), 4.0) * SKY),
        air,
        vapour: Pascals::new(VAPOUR),
        pressure: Pascals::new(101_325.0),
        wind: MetersPerSecond::new(2.0),
        rain: KilogramsPerSquareMeterSecond::new(0.0),
    };
    Meets { around, falls: (PrecipKind::DrySnow, rate), speed: MetersPerSecond::new(speed) }
}

/// The line across the yard that pickup `n` keeps to, m.
fn across(n: usize) -> f64 {
    LANES.into_iter().chain(PARKED.map(|[_, z]| z)).nth(n).unwrap_or(0.0)
}

/// Snow that came off, as a body: just clear of the sheet it left.
fn lets_go(shed: &Shed) -> BodyDesc {
    let stuff = Material { density: shed.density, friction: SNOW, ..Material::WOOD };
    let clear = Pose { position: shed.pose.position + shed.pose.rotation * (DVec3::Y * 0.01), ..shed.pose };
    let mut desc = BodyDesc::dynamic(Shape::cuboid(shed.size), stuff, clear);
    desc.velocity = shed.velocity;
    desc
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 30 kg/m² lie on cabs of 3.23 m² and a roof of 40. Braked at 3.4 m/s² the dry snow holds (3.96 m/s² by hand); at 7 it goes forward, and off the warmed cab backwards as it pulls away at 2. The shed holds its own until past noon.
    #[test]
    fn the_snow_goes_where_the_brakes_or_the_thaw_take_it() {
        let mut yard = Snowed::new().unwrap();
        let mut now = yard.doing();
        for beat in 0..60 * 120 {
            yard.beat();
            if yard.doing() != now {
                now = yard.doing();
                println!("beat {beat}, {:.1} h: {now:?}, {:.2?}", yard.hours(), yard.lies());
                if now == Morning::Driving {
                    let lies = yard.lies();
                    assert!((lies[0].on.value() - 96.9).abs() < 0.5 && (lies[5].on.value() - 1_200.0).abs() < 10.0);
                    assert!((lies[0].bears - 3.96).abs() < 0.01 && lies[2].bears < 0.4 && lies[5].bears > 100.0);
                }
                if now == Morning::Thawing {
                    let off: Vec<bool> = yard.lies().iter().map(|l| l.off).collect();
                    assert_eq!(off[..6], [false, true, true, false, false, false]);
                    // The second's roof snow came over its bonnet onto the glass, and the driver can see nothing through it;
                    // the first's snow stayed on its cab and the third's slid off behind, so both still see out.
                    let sees: Vec<f64> = yard.lies().iter().take(3).map(|l| l.sees).collect();
                    println!("through the glass: {sees:.3?}");
                    assert!(sees[1] < 0.01 && sees[0] > 0.9 && sees[2] > 0.9, "{sees:?}");
                    // Over the bonnet from the one, and left behind by the other.
                    for (body, n, _) in yard.fallen.iter().filter(|(_, n, _)| *n < 3) {
                        let rig = yard.world.pose(yard.rigs[*n].body).unwrap();
                        let at = rig.inverse().transform_point(yard.world.pose(*body).unwrap().position);
                        println!("cab {n}: {at:.2?}");
                        assert!(if *n == 1 { at.x > 1.0 } else { at.x < -0.5 });
                        assert!(at.y < 1.2);
                    }
                }
            }
            if now == Morning::Over {
                break;
            }
        }
        assert_eq!(now, Morning::Over);
        // 268 kg less the roof's 75 on 7.5 m² are 25.7 kg/m², which have come down after 8.6 h; the swept one holds 15.
        let (down, port) = (yard.down().unwrap(), yard.world.pose(yard.ports[0].roof.body()).unwrap());
        println!("the carport went after {down:.2} h and lies at {:.2?}", port.position);
        assert!(
            (down - 8.6).abs() < 0.15
                && (1.5..2.4).contains(&port.position.y)
                && yard.ports[1].leans(&yard.world) < 1e-3
        );
        assert!(yard.hours() > NIGHT + NOON && yard.lies()[5].off);
        let (body, ..) = yard.fallen.iter().find(|(_, from, _)| *from == 5).unwrap();
        println!("the shed's snow lies at {:.2?}", yard.world.pose(*body).unwrap().position);
    }
}
