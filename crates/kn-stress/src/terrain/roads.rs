//! Scene T5 (`terrain.md` §7.1): ten vehicles at 40 m/s crossing a 128 × 128 km world whose ground was rutted in 200
//! regions before the scene, while a band of heavy rain sweeps east across them; `k` times the vehicles and the
//! rutted regions at scale `k`.
//!
//! What it tries is streaming (§2.5): only the regions near a vehicle are kept made. The others go away as their
//! compressed deltas and come back, with the weather they missed, as a vehicle comes near. Each vehicle is a rig with
//! ideal drives, as T2's are (§137): a 2 t body on four rigid test wheels (`kn_couple_terrain::Shoe::wheel`) that
//! sink on Bekker's curve and leave their ruts, held to a straight lane east by rows on its velocity and heading,
//! joining the scene already at speed and let down onto the ground over its first 2 s. The ground is 0.5 m of
//! loam over clay, dry (saturation 0.25), so a wheel at speed sinks little.
//!
//! The rutted regions lie along the lanes, 6 km apart, two ruts 100 m long a region pressed 5 cm deep at 200 kPa (a
//! loaded truck's, `terrain.md` §3.3), 30 m to the side of the lane, so a vehicle passes beside them. Each vehicle
//! starts 800 m short of its lane's first rutted region, just past the 768 m at which a region is put away, so the
//! region starts away and comes back 7.2 s in, when the vehicle is 512 m from it. The front is
//! 6 km wide, rains 2.1e-6 m/s (7.6 mm/h, the American Meteorological Society's *Glossary of Meteorology* boundary of
//! heavy rain, "rain") on top of none, and moves east at 10 m/s, its leading edge starting 3 km ahead of the vehicles.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Burden, ExternalKind, ExternalRowId, Material, Notebook, Notes, Pose, RowSide, Settings, Shape,
    World,
};
use kn_terrain::{Commit, Edit, Front, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, GRAVITY, MacroMap, Strata, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals};

use super::halved::{self, Halved};
use super::{Machine, Site, drawn};
use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;
use kn_couple_terrain::Shoe;

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// A 2 t pickup, as T2's.
const BODY: DVec3 = DVec3::new(4.6, 1.0, 1.8);
const MASS: f64 = 2_000.0;
const WHEEL: [f64; 2] = [0.4, 0.25];
const AXLES: [f64; 2] = [-1.4, 1.4];
const TRACK: f64 = 0.8;
/// The speed, m/s, and the time the crane takes to let a vehicle down, s.
const SPEED: f64 = 40.0;
const LOWER: f64 = 2.0;
/// How fast the drive takes up a miss in place and in heading, 1/s.
const GAIN: f64 = 2.0;
/// The rows' caps: far above any drive, so the drives are ideal.
const DRIVE: f64 = 1e8;
/// The world's side, m; the lanes, 12.8 km apart; the rutted regions along each, 6 km apart, and the first ahead of
/// each vehicle, m.
const WORLD: f64 = 128_000.0;
const LANES: u32 = 10;
const RUTTED: u32 = 20;
const SPACING: f64 = 6_000.0;
const AHEAD: f64 = 800.0;
/// A region's side, m.
const REGION: f64 = 1_024.0;
/// The dry ground: the macro moisture byte for saturation 0.25.
const DRY: u8 = 64;

/// One vehicle, driving east along `z`.
#[derive(serde::Serialize, serde::Deserialize)]
struct Vehicle {
    z: f64,
    body: BodyId,
    wheels: Vec<Shoe>,
    /// Velocity rows along x and z, the heading row about y, and the crane.
    drive: [ExternalRowId; 4],
    /// How far east it should be, m, the time since it set off, s, and how far its axles stand below where they
    /// would on the unrutted ground, m.
    x: f64,
    time: f64,
    sunk: f64,
}

impl Vehicle {
    fn drive(&mut self, world: &mut impl Burden) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        self.sunk = WHEEL[0] + 0.5 * BODY.y - pose.position.y;
        let ease = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (self.time / LOWER).min(1.0));
        self.x += SPEED * h;
        let v = DVec3::new(SPEED + (self.x - pose.position.x) * GAIN, 0.0, (self.z - pose.position.z) * GAIN);
        let f = pose.transform_point(DVec3::X) - pose.position;
        let w = wrap(-libm::atan2(-f.z, f.x)) * GAIN;
        let crane = MASS * GRAVITY * (1.0 - ease);
        let rows = [
            (DVec3::X, DVec3::ZERO, v.x, DRIVE),
            (DVec3::Z, DVec3::ZERO, v.z, DRIVE),
            (DVec3::ZERO, DVec3::Y, w, DRIVE),
            (DVec3::Y, DVec3::ZERO, 0.0, crane),
        ];
        let mut ok = true;
        for (row, (force, moment, rate, cap)) in self.drive.iter().zip(rows) {
            let side = [RowSide::Body { body: self.body, force, point: pose.position, moment }];
            ok &= world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap, slope: 0.0, rate });
        }
        ok
    }
}

impl Halved for Vehicle {
    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        let mut book = Notebook::new(world);
        let _ = self.drive(&mut book);
        Shoe::all_foresee(&mut self.wheels, world, ground);
        for wheel in &mut self.wheels {
            let _ = wheel.prepare(&mut book, ground);
        }
        book.close()
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        Shoe::all_commits(&mut self.wheels, world, ground)
    }
}

impl Machine for Vehicle {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.tell(world, ground));
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn describe(&self) -> String {
        format!("pickup at {:.0} m, sunk {:.1} cm", self.x, self.sunk * 100.0)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a vehicle")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a vehicle")?;
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        out.roll(world, &self.wheels);
        if let Some(body) = world.pose(self.body) {
            drawn::pickup(&body, out);
            out.clad.push(self.body);
        }
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.x);
        h.f64(self.time);
    }

    fn place(&self, world: &World) -> Option<(Meters, Meters)> {
        world.pose(self.body).map(|p| (Meters::new(p.position.x), Meters::new(p.position.z)))
    }
}

/// `a` brought into (-π, π].
fn wrap(a: f64) -> f64 {
    let tau = core::f64::consts::TAU;
    let r = libm::remainder(a, tau);
    if r <= -core::f64::consts::PI { r + tau } else { r }
}

/// The vehicle numbered `id` at `x`, `z`, its wheels standing on the flat ground, facing and driving east at speed.
fn vehicle(world: &mut World, id: u32, x: f64, z: f64) -> Option<Vehicle> {
    let at = DVec3::new(x, WHEEL[0] + 0.5 * BODY.y, z);
    let material =
        Material { density: KilogramsPerCubicMeter::new(MASS / (BODY.x * BODY.y * BODY.z)), ..Material::STEEL };
    let desc = BodyDesc {
        velocity: DVec3::X * SPEED,
        ..BodyDesc::dynamic(Shape::cuboid(BODY), material, Pose::new(at, DQuat::IDENTITY))
    };
    let body = world.add_body(&desc).ok()?;
    let mut wheels = Vec::new();
    for (n, (ax, side)) in (1u32..).zip(AXLES.iter().flat_map(|&ax| [(ax, -TRACK), (ax, TRACK)])) {
        let local = DVec3::new(ax, -0.5 * BODY.y, side);
        wheels.push(Shoe::wheel(world, (body, id * 10 + n), local, WHEEL.map(Meters::new)).ok()?);
    }
    let drive = [
        row(world, body, at, DVec3::X, DVec3::ZERO)?,
        row(world, body, at, DVec3::Z, DVec3::ZERO)?,
        row(world, body, at, DVec3::ZERO, DVec3::Y)?,
        row(world, body, at, DVec3::Y, DVec3::ZERO)?,
    ];
    Some(Vehicle { z, body, wheels, drive, x, time: 0.0, sunk: 0.0 })
}

/// An ideal drive's row on `body` through `at`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}

/// The cell under `x`, `z` metres.
fn cell(x: f64, z: f64) -> CellPos {
    CellPos::under(Meters::new(x), Meters::new(z))
}

/// Two ruts 100 m long and a wheel's 0.25 m wide, 1.6 m apart, pressed 5 cm into the flat ground at 200 kPa, starting
/// at `x` and running east at `z`, their soil pushed out to both sides.
fn ruts(x: f64, z: f64, out: &mut Vec<Commit>) {
    let floor = -PER_METER / 20;
    for side in [-0.8, 0.8] {
        let (west, east) = (cell(x, z + side), cell(x + 100.0, z + side));
        for cx in west.x..east.x {
            for dz in 0..2 {
                let c = CellPos::new(cx, west.z + dz);
                let berms = [CellPos::new(cx, west.z - 1), CellPos::new(cx, west.z + 2)];
                let edit = Edit::Press { cell: c, floor, pressure: Pascals::new(200e3), berms, right: 32_768 };
                out.push(Commit { body: 0, sub: 0, edit });
            }
        }
    }
}

/// Scene T5 at scale `k`: `10 k` vehicles and `200 k` rutted regions.
#[must_use]
pub fn scene(k: u32) -> Site {
    joined(k, |_| {}, |_, _| Vec::new())
}

/// Scene T5 at scale `k` with more on it: `lay` lays more ground on its map, then `join` puts more machines in its world
/// and on its ground.
pub(crate) fn joined(
    k: u32,
    lay: impl FnOnce(&mut MacroMap),
    join: impl FnOnce(&mut World, &mut Terrain) -> Vec<Box<dyn Machine>>,
) -> Site {
    let mut world = World::new(Settings::default());
    let ground = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, PER_METER / 2), (SoilKind::Clay, 5 * PER_METER)]));
    let mut ground = ground.with_moisture(DRY);
    lay(&mut ground);
    let mut terrain = Terrain::new(ground);
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let mut commits = Vec::new();
    let lanes = LANES * k.max(1);
    let mut places = Vec::new();
    for lane in 0..lanes {
        // The lanes, spread over the world's height and staggered east so no two start together.
        let z = WORLD * (f64::from(lane) + 0.5) / f64::from(lanes);
        let first = REGION * (2.0 + f64::from(lane % 10));
        for n in 0..RUTTED {
            ruts(first + SPACING * f64::from(n) + 200.0, z + 30.0, &mut commits);
        }
        let x = first - AHEAD;
        places.push((Meters::new(x), Meters::new(z)));
        if let Some(v) = vehicle(&mut world, lane + 1, x, z) {
            machines.push(Box::new(v));
        }
    }
    let joined = join(&mut world, &mut terrain);
    places.extend(joined.iter().filter_map(|m| m.place(&world)));
    machines.extend(joined);
    // The ruts pressed and their berms settled, then everything far from the vehicles put away.
    let none = Weather::default();
    let dt = kn_units::Seconds::new(world.settings().step.value());
    let _ = terrain.step(commits, &none, dt);
    for _ in 0..600 {
        if terrain.world().active_count() == 0 && terrain.world().unstable_count() == 0 {
            break;
        }
        let _ = terrain.step(Vec::new(), &none, dt);
    }
    let _ = terrain.stream(&places);
    let front =
        Front { lead: Meters::new(REGION + 3_000.0), width: Meters::new(6_000.0), rain: MetersPerSecond::new(2.1e-6) };
    let weather = Weather { front: Some(front), ..Weather::default() };
    Site::new(world, terrain, weather, machines).streaming(10.0)
}
