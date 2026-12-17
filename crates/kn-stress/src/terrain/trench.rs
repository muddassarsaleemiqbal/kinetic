//! Scene T1 (`terrain.md` §7.1; plan 17.7): an excavator digging a 100 m trench, 2 m wide, to bedrock 2.5 m down
//! through loam, clay and sand, and pouring a spoil heap along it; `k` excavators in `k` trenches 12 m apart at
//! scale `k`.
//!
//! The excavator is a rig with ideal drives, as plan 1.10 has it until the machines of 1e: its bucket follows its
//! dig cycle through rows that hold the bucket's velocity and keep it square, as a hydraulic arm under a stiff
//! controller would, and its carrier rests on the ground's columns (`kn_couple_terrain::Rest`) and is driven along
//! the trench to stay ahead of the face. The bucket's lip cuts through its row at Reece's draft, its swept cells go
//! to the terrain as sorted cuts, the soil rides in the bucket as a payload and is poured beside the trench at
//! Beverloo's rate through the bucket's mouth (`kn_couple_terrain::Bucket`).
//!
//! The trench is dug in 2.5 m segments; in each, the 1 m bucket makes 0.3 m passes, each lane in turn, from the
//! trench already open behind it, so the lip enters the bank only as it advances. The first segment starts from a
//! pit dug out at the start, its soil dropped on the spoil line.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_tool::circular_discharge;
use kn_terrain_world::{CellPos, MacroMap, Strata, World as Ground};
use kn_units::{Kilograms, Meters, MetersPerSecondSquared, Radians};

use super::{Machine, Site};
use crate::Hasher;
use kn_couple_terrain::{Bucket, Rest};

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The trench's segments, each this long: 40 make 100 m.
const SEGMENT: f64 = 2.5;
const SEGMENTS: u32 = 40;
/// Each pass's depth, and the passes to bedrock in each lane (the last stops at it).
const LEVEL: f64 = 0.3;
const LEVELS: u32 = 9;
/// Lanes across the 2 m trench, one bucket wide each.
const LANES: u32 = 2;
/// The bucket's speed in the air and through the bank, m/s.
const AIR: f64 = 2.0;
const DRAG: f64 = 1.0;
/// The height the bucket swings at, m.
const SWING: f64 = 1.5;
/// The spoil line's distance from the trench's middle, m.
const SPOIL: f64 = 3.5;
/// The height the bucket tips into a truck from, m: its bottom clear of a loaded truck's sides (scene T6).
const HIGH: f64 = 3.0;
/// Trenches apart at scale `k`, m.
const SPACING: f64 = 12.0;
/// The bucket's mouth as a circular opening for Beverloo's law: 0.8 m across (`docs/decisions.md` §137).
const MOUTH: f64 = 0.8;
/// The rows' caps: far above any draft or load, so the drives are ideal.
const DRIVE: f64 = 1e8;

/// The bucket: a 1 m by 0.6 m by 1 m steel box; its lip along the front face's bottom edge.
const BUCKET: DVec3 = DVec3::new(1.0, 0.6, 1.0);
const LIP: DVec3 = DVec3::new(0.5, -0.3, 0.0);

/// One excavator.
pub(super) struct Excavator {
    /// Its trench's middle line, z.
    line: f64,
    bucket: Bucket,
    body: BodyId,
    /// The bucket's drive rows: x, y, z, then turning about x, y, z.
    drive: [ExternalRowId; 6],
    carrier: BodyId,
    rest: Rest,
    travel: ExternalRowId,
    /// The pass under way, and its leg.
    pass: u32,
    leg: u32,
    /// Mass to pour this step left over from whole ticks.
    spare: f64,
    /// Whether a truck stands under its chute (set by its crew each step), whether this pass's load goes into it,
    /// and what it tipped in this step, for the crew to hand on.
    pub(super) ready: bool,
    into: bool,
    tipped: Ledger,
}

impl Excavator {
    /// The lip's target for the current leg and the speed to reach it; `None` once the trench is done.
    fn target(&self) -> Option<(DVec3, f64)> {
        if self.pass >= SEGMENTS * LEVELS * LANES {
            return None;
        }
        let s = f64::from(self.pass / (LEVELS * LANES));
        let level = f64::from(self.pass % (LEVELS * LANES) / LANES);
        let lane = f64::from(self.pass % LANES);
        let (start, end) = (SEGMENT * s - 0.5, SEGMENT * (s + 1.0));
        let z = self.line - 0.5 + lane;
        let floor = -LEVEL * (level + 1.0);
        Some(match self.leg {
            0 => (DVec3::new(start, SWING, z), AIR),
            1 => (DVec3::new(start, floor, z), AIR),
            2 => (DVec3::new(end, floor, z), DRAG),
            3 => (DVec3::new(end, SWING, z), AIR),
            _ if self.into => (DVec3::new(SEGMENT * (s + 0.5), HIGH, self.line - SPOIL), AIR),
            _ => (DVec3::new(SEGMENT * (s + 0.5), SWING, self.line + SPOIL), AIR),
        })
    }

    /// Where a truck stands to be loaded, (x, z): under the chute, across the trench from the spoil line, beside the
    /// segment being dug.
    pub(super) fn chute(&self) -> (f64, f64) {
        let s = f64::from(self.pass.min(SEGMENTS * LEVELS * LANES - 1) / (LEVELS * LANES));
        (SEGMENT * (s + 0.5), self.line - SPOIL)
    }

    /// Whether this pass's load is going into the truck: the truck must not leave yet.
    pub(super) const fn loading(&self) -> bool {
        self.into
    }

    /// Takes what it tipped into the truck this step.
    pub(super) fn take_tipped(&mut self) -> Ledger {
        core::mem::take(&mut self.tipped)
    }

    /// Gives back soil it tipped that the truck could not take, to keep in its own account.
    pub(super) fn keep_tipped(&mut self, mut soil: Ledger) {
        let _ = self.tipped.absorb(&mut soil);
    }

    /// The face's x: where the passes under way end.
    fn face(&self) -> f64 {
        SEGMENT * f64::from(self.pass.min(SEGMENTS * LEVELS * LANES - 1) / (LEVELS * LANES) + 1)
    }

    /// Sets the bucket's drive rows to move its lip toward `target` at up to `speed`, square.
    fn drive(&self, world: &mut World, target: DVec3, speed: f64) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let lip = pose.transform_point(LIP);
        let h = world.settings().step.value();
        let to = target - lip;
        let v = to.normalize_or_zero() * speed.min(to.length() / h);
        let axes = [DVec3::X, DVec3::Y, DVec3::Z];
        let mut ok = true;
        for (i, (row, axis)) in self.drive.iter().zip(axes.iter().chain(&axes)).enumerate() {
            let (force, moment, rate) =
                if i < 3 { (*axis, DVec3::ZERO, v.dot(*axis)) } else { (DVec3::ZERO, *axis, 0.0) };
            let side = [RowSide::Body { body: self.body, force, point: pose.position, moment }];
            ok &= world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate });
        }
        ok
    }

    /// Drives the carrier toward standing 4 m ahead of the face, at up to 0.5 m/s.
    fn travel(&self, world: &mut World) -> bool {
        let Some(pose) = world.pose(self.carrier) else { return false };
        let rate = ((self.face() + 4.0 - pose.position.x) * 2.0).clamp(-0.5, 0.5);
        let side = [RowSide::Body { body: self.carrier, force: DVec3::X, point: pose.position, moment: DVec3::ZERO }];
        world.set_external_row_sides(self.travel, &side)
            && world.set_external_row(self.travel, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate })
    }

    /// The ticks to pour this step: Beverloo's flow through the mouth, of the kind the load holds most of.
    fn pour_ticks(&mut self, world: &World) -> u64 {
        let load = self.bucket.load().soil();
        let Some(kind) = SoilKind::ALL.into_iter().max_by_key(|&k| load.ticks(k)) else { return 0 };
        let p = kind.params();
        let g = MetersPerSecondSquared::new(world.settings().gravity.length());
        let flow = circular_discharge(p.loose_density, g, Meters::new(MOUTH), p.grain).value();
        let mass = flow * world.settings().step.value() + self.spare;
        let Some((ticks, rest)) = ticks_in(Kilograms::new(mass)) else { return 0 };
        self.spare = rest.value();
        ticks
    }
}

impl Machine for Excavator {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let lip = world.pose(self.body).map(|p| p.transform_point(LIP));
        if let (Some((target, speed)), Some(lip)) = (self.target(), lip) {
            let pouring = self.leg >= 5;
            if !pouring && (target - lip).length() < 1e-6 {
                self.leg += 1;
                if self.leg == 4 {
                    self.into = self.ready;
                }
            }
            let (target, speed) = self.target().unwrap_or((target, speed));
            let _ = self.drive(world, target, speed);
        } else if let Some(lip) = lip {
            let _ = self.drive(world, lip, 0.0);
        }
        let _ = self.travel(world);
        let _ = self.rest.prepare(world, ground);
        let _ = self.bucket.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.bucket.commits(world, ground));
        let reached = self
            .target()
            .zip(world.pose(self.body))
            .is_some_and(|((t, _), p)| (t - p.transform_point(LIP)).length() < 1e-6);
        if self.leg >= 4 && (self.leg > 4 || reached) {
            self.leg = 5;
            let ticks = self.pour_ticks(world);
            if self.into {
                let mut soil = self.bucket.tip(world, ticks);
                let _ = self.tipped.absorb(&mut soil);
            } else {
                out.extend(self.bucket.pour(world, ticks));
            }
            if self.bucket.load().soil().total() == 0 {
                self.pass += 1;
                self.leg = 0;
                self.spare = 0.0;
                self.into = false;
            }
        }
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.bucket.id() && self.bucket.fill(world, soil)
    }

    fn carried(&self) -> Ledger {
        let mut soil = *self.bucket.load().soil();
        let _ = soil.absorb(&mut self.tipped.clone());
        soil
    }

    fn describe(&self) -> String {
        format!("pass {} leg {} load {:.0} kg", self.pass, self.leg, self.bucket.load().soil().mass().value())
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.pass));
        h.u64(u64::from(self.leg));
        h.f64(self.spare);
        h.u64(u64::from(self.into));
    }
}

/// The ground: 0.5 m of loam over 1 m of clay over 1 m of sand on bedrock.
pub(super) fn ground() -> MacroMap {
    let m = |x: i64| x * PER_METER;
    MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, m(1) / 2), (SoilKind::Clay, m(1)), (SoilKind::Sand, m(1))]))
}

/// One excavator on the trench along `line`, numbered `id`.
pub(super) fn excavator(world: &mut World, id: u32, line: f64) -> Option<Excavator> {
    let lip = DVec3::new(-0.5, SWING, line - 0.5);
    let shape = Shape::cuboid(BUCKET);
    let body = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(lip - LIP))).ok()?;
    let ends = [LIP - DVec3::Z * 0.5, LIP + DVec3::Z * 0.5];
    let floor = (DVec3::new(0.0, -0.3, 0.0), Meters::new(1.0), Meters::new(1.0));
    let bucket = Bucket::new(world, (body, id), ends, Radians::new(60f64.to_radians()), floor).ok()?;
    let at = lip - LIP;
    let drive = [
        row(world, body, at, DVec3::X, DVec3::ZERO)?,
        row(world, body, at, DVec3::Y, DVec3::ZERO)?,
        row(world, body, at, DVec3::Z, DVec3::ZERO)?,
        row(world, body, at, DVec3::ZERO, DVec3::X)?,
        row(world, body, at, DVec3::ZERO, DVec3::Y)?,
        row(world, body, at, DVec3::ZERO, DVec3::Z)?,
    ];
    let hull = Shape::cuboid(DVec3::new(4.0, 1.0, 3.0));
    let stand = DVec3::new(SEGMENT + 4.0, 0.5, line);
    let carrier = world.add_body(&BodyDesc::dynamic(hull, Material::STEEL, Pose::at(stand))).ok()?;
    let travel = row(world, carrier, stand, DVec3::X, DVec3::ZERO)?;
    let rest = Rest::new(carrier, hull, 0.6)?;
    let (ready, into, tipped) = (false, false, Ledger::default());
    Some(Excavator {
        line,
        bucket,
        body,
        drive,
        carrier,
        rest,
        travel,
        pass: 0,
        leg: 0,
        spare: 0.0,
        ready,
        into,
        tipped,
    })
}

/// An ideal drive's row on `body` through `at`: a force along `force` or a moment about `moment`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}

/// The starting pit behind each trench, to bedrock, and its soil spread along the spoil line beside it.
pub(super) fn pit(terrain: &mut Terrain, lines: &[f64]) {
    let cell = |m: f64| (0i64..).take(4096).find(|&i| f64_of(i) * 0.125 >= m).unwrap_or(0);
    let mut cuts = Vec::new();
    for (body, line) in (0u32..).zip(lines) {
        let z0 = cell(line + 1.0) - 16;
        for z in z0..z0 + 16 {
            for x in -20..0 {
                let sub = u32::try_from(cuts.len()).unwrap_or(u32::MAX);
                cuts.push(Commit { body, sub, edit: Edit::Cut { cell: CellPos::new(x, z), units: 3 * PER_METER } });
            }
        }
    }
    let _ = terrain.step(cuts, &Weather::default(), kn_units::Seconds::new(1.0 / 240.0));
    let mut drops = Vec::new();
    for (body, mut soil) in terrain.take_cut() {
        let line = lines.get(usize::try_from(body).unwrap_or(usize::MAX)).copied().unwrap_or(0.0);
        let z0 = cell(line + SPOIL - 0.5);
        let cells: Vec<CellPos> = (z0..z0 + 8).flat_map(|z| (-20..0).map(move |x| CellPos::new(x, z))).collect();
        let mut left = u64::try_from(cells.len()).unwrap_or(1);
        for c in cells {
            let share = soil.total() / left.max(1);
            left = left.saturating_sub(1);
            let part = soil.take(share);
            for kind in SoilKind::ALL {
                let ticks = u32::try_from(part.ticks(kind)).unwrap_or(u32::MAX);
                if ticks > 0 {
                    let sub = u32::try_from(drops.len()).unwrap_or(u32::MAX);
                    drops.push(Commit { body, sub, edit: Edit::Deposit { cell: c, kind, ticks } });
                }
            }
        }
    }
    let _ = terrain.step(drops, &Weather::default(), kn_units::Seconds::new(1.0 / 240.0));
}

/// Scene T1 at scale `k`.
#[must_use]
pub fn scene(k: u32) -> Site {
    let mut world = World::new(Settings::default());
    let lines: Vec<f64> = (0..k.max(1)).map(|j| SPACING * f64::from(j)).collect();
    let mut terrain = Terrain::new(ground());
    pit(&mut terrain, &lines);
    let mut machines: Vec<Box<dyn super::Machine>> = Vec::new();
    for (id, line) in (1u32..).zip(&lines) {
        if let Some(e) = excavator(&mut world, id, *line) {
            machines.push(Box::new(e));
        }
    }
    Site::new(world, terrain, Weather::default(), machines)
}

/// `n` as an `f64` (exact for the small counts here).
fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
