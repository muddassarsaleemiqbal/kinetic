//! Random buckets: of any width, weight and rake, pushed, sunk, tilted, turned and emptied at random in ground of random layers,
//! dry or wet.
//!
//! Whatever they do no soil is made or lost: kind by kind, to the tick, what the bank has given up is what lies about, flies and is
//! carried. The bucket's motion always has numbers, and the ground, which only resists, never flings it past what drives it.

use kn_couple_terrain::Bucket;
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{MacroMap, Strata};
use kn_units::{CubicMeters, Meters, Radians, SquareMeters};

use super::Trial;
use crate::hash::Hasher;
use crate::rng::Rng;

/// Steps of the world to one of the case's, and how many of those it is driven one way.
const BEATS: u32 = 8;
const HOLDS: u32 = 15;
/// Its number in the ground's commits.
const ID: u32 = 7;
/// The soils it digs in.
const KINDS: [SoilKind; 6] =
    [SoilKind::Sand, SoilKind::Loam, SoilKind::Clay, SoilKind::Gravel, SoilKind::Peat, SoilKind::Silt];

/// A bucket, the ground it works and what drives it.
pub(super) struct Digger {
    world: World,
    terrain: Terrain,
    bucket: Bucket,
    body: BodyId,
    /// The rows that drive it along and about each axis, their most, N and N·m, and how fast they go, m/s and rad/s.
    rows: [ExternalRowId; 6],
    caps: [f64; 6],
    rates: [f64; 6],
    rng: Rng,
    /// Soil taken for it that its load refused.
    spare: Ledger,
    /// How far its corners are from its middle, m, and the fastest it has been driven yet, m/s.
    reach: f64,
    driven: f64,
    made: String,
}

/// A random bucket over random ground.
pub(super) fn digger(rng: &mut Rng) -> Result<Digger, String> {
    let layers: Vec<(SoilKind, i64)> = (0..=rng.below(3))
        .map(|_| {
            let kind = KINDS.get(rng.below(KINDS.len())).copied().unwrap_or(SoilKind::Loam);
            (kind, i64::try_from(2_500 + rng.below(60_000)).unwrap_or(2_500))
        })
        .collect();
    let wet = u8::try_from(rng.below(256)).unwrap_or(0);
    let terrain = Terrain::new(MacroMap::flat(0, Strata::new(&layers)).with_moisture(wet));
    let size = DVec3::new(rng.log_range(0.2, 2.0), rng.log_range(0.2, 1.6), rng.log_range(0.2, 4.0));
    let struck = 0.6 * size.x * size.y * size.z;
    let mass = rng.log_range(100.0, 600.0) * struck;
    let rake = rng.range(20.0, 90.0);
    let half = 0.5 * size;
    let mut world = World::new(Settings::default());
    let shape = Shape::cuboid(size);
    let of = mass / (size.x * size.y * size.z);
    let material = Material { density: kn_units::KilogramsPerCubicMeter::new(of), ..Material::STEEL };
    let start = DVec3::Y * (half.y + rng.range(0.0, 0.3));
    let body = world
        .add_body(&BodyDesc::dynamic(shape, material, Pose::at(start)))
        .map_err(|e| format!("built a body the core refuses: {e}"))?;
    // Its lip at the foot of its front.
    let ends = [DVec3::new(half.x, -half.y, -half.z), DVec3::new(half.x, -half.y, half.z)];
    let floor = (DVec3::Y * -half.y, Meters::new(size.x), Meters::new(size.z));
    let thick = Meters::new(rng.range(0.005, 0.05));
    let mut bucket = Bucket::new(&mut world, (body, ID), ends, Radians::new(rake.to_radians()), floor)
        .map_err(|e| format!("no bucket: {e:?}"))?
        .of(thick, CubicMeters::new(struck));
    if rng.chance(0.5) {
        bucket.open(SquareMeters::new(2.0 * (size.x * size.y + size.x * size.z + size.y * size.z)));
    }
    // As strong as holds it full, up to fifteen times that.
    let weight = (mass + 2.0 * struck * 2_200.0) * world.settings().g().value();
    let push = weight * rng.log_range(2.0, 15.0);
    let caps = [push, push, push, push * size.length(), push * size.length(), push * size.length()];
    let rows = add_rows(&mut world, body, start)?;
    let made = format!(
        "{size:.2} m, {mass:.0} kg, rake {rake:.0}°, lip {thick:?}, {push:.3e} N, in {layers:?} at wetness {wet}, from {start:.2}"
    );
    let reach = half.length();
    Ok(Digger {
        world,
        terrain,
        bucket,
        body,
        rows,
        caps,
        rates: [0.0; 6],
        rng: Rng::new(rng.next_u64()),
        spare: Ledger::new(),
        reach,
        driven: 1.0,
        made,
    })
}

/// What each row pushes along and about.
fn sides(body: BodyId, point: DVec3) -> [RowSide; 6] {
    let along = |force: DVec3| RowSide::Body { body, force, point, moment: DVec3::ZERO };
    let about = |moment: DVec3| RowSide::Body { body, force: DVec3::ZERO, point, moment };
    [along(DVec3::X), along(DVec3::Y), along(DVec3::Z), about(DVec3::X), about(DVec3::Y), about(DVec3::Z)]
}

/// The rows that drive `body`, idle.
fn add_rows(world: &mut World, body: BodyId, at: DVec3) -> Result<[ExternalRowId; 6], String> {
    let mut out = Vec::with_capacity(6);
    for side in sides(body, at) {
        let idle = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        out.push(world.add_external_row(&[side], idle).map_err(|e| format!("no row: {e:?}"))?);
    }
    out.try_into().map_err(|_| String::from("not six rows"))
}

impl Digger {
    /// A new way to go. It is tilted back towards level, so that it does not turn over and over.
    fn next(&mut self) {
        let r = &mut self.rng;
        let fast = r.log_range(0.05, 3.0);
        let pose = self.world.pose(self.body).unwrap_or(Pose::IDENTITY);
        let nose = pose.rotation * DVec3::X;
        let ahead = DVec3::new(nose.x, 0.0, nose.z).normalize_or(DVec3::X);
        let side = DVec3::new(-ahead.z, 0.0, ahead.x);
        let goes = ahead * r.range(-0.3, 1.0) * fast + side * (r.range(-0.2, 0.2) * fast);
        // It works between a metre under the ground and one over it.
        let up = det::clamp(r.range(-1.0, 1.0) - 0.7 * pose.position.y, -1.0, 1.0) * fast * 0.5;
        let tilt = r.range(-1.0, 1.0) - 1.5 * nose.y;
        let tilts = side * tilt;
        self.rates = [goes.x, up, goes.z, tilts.x, r.range(-0.5, 0.5), tilts.z];
        let turns = tilt.abs() + 0.5;
        self.driven = det::max(self.driven, 1.5 * fast + turns * self.reach);
        if r.chance(0.15) {
            let share = u64::try_from(r.below(101)).unwrap_or(0);
            let ticks = self.bucket.load().soil().total() / 100 * share;
            let poured = self.bucket.pour(&mut self.world, ticks.max(1));
            self.commit(poured);
        }
    }

    /// Steps the ground with `commits`, and gives the bucket what it cut.
    fn commit(&mut self, commits: Vec<Commit>) {
        let dt = self.world.settings().step;
        let _ = self.terrain.step(commits, &Weather::default(), dt);
        for (_, mut soil) in self.terrain.take_cut() {
            if !self.bucket.fill(&mut self.world, &mut soil) {
                let _ = self.spare.absorb(&mut soil);
            }
        }
    }

    /// One step of the world and the ground.
    fn beat(&mut self) {
        if let Some(pose) = self.world.pose(self.body) {
            let driven = self.rows.iter().zip(sides(self.body, pose.position)).zip(self.caps.iter().zip(self.rates));
            for ((&row, side), (&cap, rate)) in driven {
                let _ = self.world.set_external_row_sides(row, &[side]);
                let _ = self.world.set_external_row(row, ExternalKind::Bounded { cap, slope: 0.0, rate });
            }
        }
        let _ = self.bucket.prepare(&mut self.world, self.terrain.world());
        self.world.step();
        let mut commits = self.bucket.commits(&mut self.world, self.terrain.world());
        commits.extend(self.bucket.discharge(&mut self.world));
        self.commit(commits);
    }

    /// It has numbers and is not flung.
    fn sound(&self) -> Result<(), String> {
        let (Some(p), Some((v, w))) = (self.world.pose(self.body), self.world.velocity(self.body)) else {
            return Err("it is gone".into());
        };
        if !(p.position.is_finite() && p.rotation.is_finite() && v.is_finite() && w.is_finite()) {
            return Err(format!("not finite: {p:?} {v} {w}"));
        }
        if self.world.faults() > 0 {
            return Err(format!("{} tree faults", self.world.faults()));
        }
        let fast = v.length() + w.length() * self.reach;
        if fast > 3.0 * self.driven + 2.0 {
            return Err(format!("at {fast:.1} m/s, driven at {:.1}: {p:?} {v:.2} {w:.2}", self.driven));
        }
        let held = self.bucket.cutter().draft(&self.world).value();
        if !(held.is_finite() && held >= 0.0) {
            return Err(format!("held with {held} N"));
        }
        Ok(())
    }

    /// No soil is made or lost.
    fn counted(&self) -> Result<(), String> {
        let ground = self.terrain.world();
        let Some(dug) = ground.dug() else { return Err("dug more than there is a number for".into()) };
        let (moved, carried) = (ground.total(), self.bucket.load().soil());
        for kind in SoilKind::ALL {
            let has = moved.ticks(kind) + carried.ticks(kind) + self.spare.ticks(kind);
            if dug.ticks(kind) != has {
                let lost = i128::from(dug.ticks(kind)) - i128::from(has);
                return Err(format!("{lost} ticks of {kind:?} lost of {} dug", dug.ticks(kind)));
            }
        }
        Ok(())
    }
}

impl Trial for Digger {
    fn step(&mut self, step: u32) -> Result<(), String> {
        if step.is_multiple_of(HOLDS) {
            self.next();
        }
        for _ in 0..BEATS {
            self.beat();
            self.sound().map_err(|e| format!("{e}; {}", self.made))?;
        }
        self.counted().map_err(|e| format!("{e}; {}", self.made))?;
        if std::env::var_os("KN_FZ_SAY").is_some() {
            let (p, v) = (self.world.pose(self.body), self.world.velocity(self.body));
            let held = self.bucket.cutter().draft(&self.world);
            println!("{step} {p:.3?} {v:.3?} held {held:.1?} full {:.2?} asked {:.2?}", self.bucket.full(), self.rates);
        }
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.world(&self.world);
        self.bucket.load().soil().all().iter().chain(&self.terrain.world().total().all()).for_each(|&t| h.u64(t));
    }
}
