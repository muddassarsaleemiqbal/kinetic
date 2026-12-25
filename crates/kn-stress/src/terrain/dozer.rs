//! Scene T3 (`terrain.md` §7.1): a 40 t crawler dozer with a 4 m blade pushing a 50 m³ heap of loose loam and gravel
//! (about 83 t) 40 m across uneven ground, then going round the heap and pushing it back; `k` dozers in lanes 24 m
//! apart at scale `k`.
//!
//! The dozer is a rig with ideal drives, as plan 1.10 has it until the machines of 1e (§137): its hull stands on two
//! tracks of seven shoes each (`kn_couple_terrain::Shoe`), which sink into the soil on Bekker's curve, hold it sideways
//! to the soil's strength and leave their ruts (§142); rows hold its velocity across the ground and its heading, as a
//! stiff controller on its tracks would (their grouser thrust comes with the crawler of 1e); it pitches and rolls with
//! the ground. Its blade (`kn_couple_terrain::Blade`) resists through its row at the pile's Coulomb push plus
//! Reece's cut where the ground rises into its edge, and shoves the pile as loose ground; what spills past its ends
//! lies as windrows by the ground's own relaxation (`terrain.md` §4.2 B, §4.3). Going round, the blade is raised.
//!
//! The heap is laid as loose soil when the scene is built, 6 m long, 4 m wide and 50/24 m tall, half loam and half
//! gravel by volume; its first seconds are its slump to repose.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Notes, Pose, RowSide, Settings, Shape, World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::{CELL, CellPos, MacroCell, MacroMap, MacroTile, Strata, UNIT, World as Ground};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, Radians, Seconds};

use super::halved::{self, Halved};
use super::{Machine, Site, drawn};
use crate::Hasher;
use crate::save::part;
use crate::seen::{Crawling, Moving};
use kn_couple_terrain::{Blade, Shoe};

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The hull: 5 m long, 1.5 m tall, 3.4 m wide, 40 t.
pub(crate) const HULL: DVec3 = DVec3::new(5.0, 1.5, 3.4);
const MASS: f64 = 40_000.0;
/// Each track: seven shoes 0.46 m long and 0.6 m wide under the hull's bottom, their centres 1.4 m either side of its
/// middle, 3.22 m of track on the ground (about 100 kPa under the 40 t: a crawler dozer of this weight carries
/// 60-110 kPa; Wong, *Theory of Ground Vehicles*, 2008, ch. 5).
const SHOES: u32 = 7;
const SHOE: [f64; 2] = [0.46, 0.6];
pub(crate) const GAUGE: f64 = 1.4;
/// The blade: 4 m wide, its mouldboard 1.7 m tall, its face at 55° at the edge; its edge 0.6 m ahead of the hull and
/// 5 cm above its tracks' bottom.
pub(crate) const WIDTH: f64 = 4.0;
pub(crate) const HEIGHT: f64 = 1.7;
pub(crate) const RAKE: f64 = 55.0;
pub(crate) const EDGE: DVec3 = DVec3::new(3.1, -0.7, 0.0);
/// Pushing, backing and travelling speeds, m/s, and the turning rate, rad/s.
pub(crate) const PUSHING: f64 = 1.2;
pub(crate) const BACKING: f64 = 1.5;
pub(crate) const TRAVEL: f64 = 2.0;
pub(crate) const TURN: f64 = 0.4;
/// Each push's length; the back-up after it; how far aside it goes round the heap; how far past it it goes.
pub(crate) const PUSH: f64 = 40.0;
pub(crate) const BACK: f64 = 3.0;
pub(crate) const SIDE: f64 = 7.0;
pub(crate) const PASS: f64 = 20.0;
/// Lanes apart at scale `k`, m.
pub(crate) const SPACING: f64 = 24.0;
/// The heap: from 4 m to 10 m ahead of the hull's centre, 4 m wide, 50 m³.
const HEAP: [f64; 2] = [4.0, 10.0];
const HEAP_WIDTH: f64 = 4.0;
const HEAP_VOLUME: f64 = 50.0;
/// The rows' caps: far above any push, so the drives are ideal.
const DRIVE: f64 = 1e8;

/// One dozer.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Dozer {
    /// Its lane's middle line, z.
    line: f64,
    body: BodyId,
    blade: Blade,
    /// Its tracks' shoes, left track then right, rear to front.
    shoes: Vec<Shoe>,
    /// Velocity rows along x and z, and the heading row about y.
    drive: [ExternalRowId; 3],
    /// The leg under way: push, back up, out aside, past the heap, back in, turn about.
    leg: u32,
    /// Which way it pushes: +1 along x, -1 against it.
    way: f64,
    /// The hull's x where this push began.
    anchor: f64,
    /// How high its blade is seen over its work, m.
    up: f64,
}

impl Dozer {
    /// The leg's goal: where the hull's centre goes (x, z), at what speed, at what heading.
    fn goal(&self) -> (f64, f64, f64, f64) {
        let (s, a, l) = (self.way, self.anchor, self.line);
        let heading = if s > 0.0 { 0.0 } else { core::f64::consts::PI };
        let end = a + s * PUSH;
        match self.leg {
            0 => (end, l, PUSHING, heading),
            1 => (end - s * BACK, l, BACKING, heading),
            2 => (end - s * BACK, l + SIDE, TRAVEL, heading),
            3 => (end + s * PASS, l + SIDE, TRAVEL, heading),
            4 => (end + s * PASS, l, TRAVEL, heading),
            _ => (end + s * PASS, l, 0.0, heading + core::f64::consts::PI),
        }
    }

    /// Sets the drive rows toward the leg's goal; whether the hull is there (and, turning, faces the new way).
    fn drive(&self, world: &mut World) -> Option<bool> {
        let pose = world.pose(self.body)?;
        let h = world.settings().step.value();
        let (x, z, speed, heading) = self.goal();
        let to = DVec3::new(x - pose.position.x, 0.0, z - pose.position.z);
        let v = to.normalize_or_zero() * speed.min(to.length() / h);
        let f = pose.transform_point(DVec3::X) - pose.position;
        let turn = wrap(heading - libm::atan2(-f.z, f.x));
        let w = (turn / h).clamp(-TURN, TURN);
        let rows = [(DVec3::X, DVec3::ZERO, v.x), (DVec3::Z, DVec3::ZERO, v.z), (DVec3::ZERO, DVec3::Y, w)];
        let mut ok = true;
        for (row, (force, moment, rate)) in self.drive.iter().zip(rows) {
            let side = [RowSide::Body { body: self.body, force, point: pose.position, moment }];
            ok &= world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate });
        }
        let there = to.length() < 1e-6 && (self.leg < 5 || turn.abs() < 1e-6);
        ok.then_some(there)
    }
}

impl Halved for Dozer {
    fn begin(&mut self, world: &mut World) {
        if self.drive(world) == Some(true) {
            if self.leg >= 5 {
                self.leg = 0;
                self.way = -self.way;
                self.anchor = world.pose(self.body).map_or(self.anchor, |p| p.position.x);
            } else {
                self.leg += 1;
            }
            let _ = self.drive(world);
        }
    }

    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        let Self { shoes, blade, leg, .. } = self;
        // Its blade's look is as long as its tracks' and its belly's together.
        rayon::join(
            || Shoe::all_foresee(shoes, world, ground),
            || {
                if *leg == 0 {
                    blade.foresee(world, ground);
                }
            },
        );
        Notes::default()
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        for shoe in &mut self.shoes {
            let _ = shoe.prepare(world, ground);
        }
        self.up = drawn::lifted(self.up, self.leg != 0, world.settings().step.value());
        let _ = if self.leg == 0 { self.blade.prepare(world, ground) } else { self.blade.raise(world) };
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let Self { shoes, blade, .. } = self;
        let (mut out, shod) = rayon::join(|| blade.commits(world, ground), || Shoe::all_commits(shoes, world, ground));
        out.extend(shod);
        out
    }
}

impl Machine for Dozer {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.tell(world, ground));
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.blade.id() && self.blade.fill(soil)
    }

    fn carried(&self) -> Ledger {
        *self.blade.held()
    }

    fn describe(&self) -> String {
        let does = match self.leg {
            0 => "pushing",
            1 => "backing up",
            2..5 => "going round its heap",
            _ => "turning about",
        };
        format!("dozer: {does}, {:.0} kN on the blade", self.blade.push() / 1e3)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a dozer")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a dozer")?;
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        out.tracks.extend(Crawling::of(self.body, &self.shoes));
        if let Some(hull) = world.pose(self.body) {
            drawn::dozer(&hull, out);
            drawn::blade(&hull, (EDGE, WIDTH), self.up, out);
            out.clad.push(self.body);
        }
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.leg));
        h.f64(self.way);
        h.f64(self.anchor);
    }
}

/// `a` brought into (-π, π].
pub(crate) fn wrap(a: f64) -> f64 {
    let tau = core::f64::consts::TAU;
    let r = libm::remainder(a, tau);
    if r <= -core::f64::consts::PI { r + tau } else { r }
}

/// The ground: 0.5 m of loam over 2 m of clay, rolling: two crossing triangle waves of 32 m and 24 m in the 2 m
/// macro nodes, up to 0.48 m and 0.3 m tall, so every slope is a few per cent.
pub(crate) fn ground() -> MacroMap {
    let m = |x: i64| x * PER_METER;
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, m(1) / 2), (SoilKind::Clay, m(2))]));
    for tx in -1i64..=1 {
        for tz in -1i64..=1 {
            let mut tile = MacroTile::filled(MacroCell::default());
            for j in 0i64..128 {
                for i in 0i64..128 {
                    let (gi, gj) = (tx * 128 + i, tz * 128 + j);
                    let a = ((gi * 3 + gj).rem_euclid(16) - 8).abs() * 60;
                    let b = ((gj * 5 + gi * 2).rem_euclid(12) - 6).abs() * 50;
                    if let (Some(c), Ok(e)) = (tile.cell_mut(i, j), i32::try_from(a + b)) {
                        c.elevation_mm = e;
                    }
                }
            }
            map.set_tile(tx, tz, tile);
        }
    }
    map
}

/// The cell holding the point `x` metres along an axis.
pub(crate) fn cell(x: f64) -> i64 {
    CellPos::under(Meters::new(x), Meters::new(0.0)).x
}

/// The heap in front of each lane's dozer, as the terrain's deposits; the soil laid.
pub(crate) fn heap(terrain: &mut Terrain, lines: &[f64]) -> Ledger {
    let c = CELL.value();
    let height = HEAP_VOLUME / ((HEAP[1] - HEAP[0]) * HEAP_WIDTH);
    let per_kind = |kind: SoilKind| {
        let density: KilogramsPerCubicMeter = kind.params().loose_density;
        ticks_in(Kilograms::new(0.5 * c * c * height * density.value())).map_or(0, |(t, _)| t)
    };
    let mut placed = Ledger::default();
    let mut drops = Vec::new();
    for (body, line) in (0u32..).zip(lines) {
        for z in cell(line - 0.5 * HEAP_WIDTH)..cell(line + 0.5 * HEAP_WIDTH) {
            for x in cell(HEAP[0])..cell(HEAP[1]) {
                for kind in [SoilKind::Loam, SoilKind::Gravel] {
                    let ticks = per_kind(kind);
                    let Ok(n) = u32::try_from(ticks) else { continue };
                    if n > 0 && placed.add(kind, ticks) {
                        let sub = u32::try_from(drops.len()).unwrap_or(u32::MAX);
                        drops.push(Commit {
                            body,
                            sub,
                            edit: Edit::Deposit { cell: CellPos::new(x, z), kind, ticks: n },
                        });
                    }
                }
            }
        }
    }
    let _ = terrain.step(drops, &Weather::default(), Seconds::new(1.0 / 240.0));
    placed
}

/// One dozer in the lane along `line`, numbered `id`, its hull's centre at x = 0 and its bottom just above `map`'s
/// ground under its footprint.
pub(super) fn dozer(world: &mut World, map: &MacroMap, id: u32, line: f64) -> Option<Dozer> {
    let mut top = f64::NEG_INFINITY;
    for x in cell(-0.5 * HULL.x)..=cell(0.5 * HULL.x) {
        for z in cell(line - 0.5 * HULL.z)..=cell(line + 0.5 * HULL.z) {
            top = top.max(f64_of(map.height_units(CellPos::new(x, z))) * UNIT.value());
        }
    }
    let at = DVec3::new(0.0, top + 0.5 * HULL.y + 0.02, line);
    let shape = Shape::cuboid(HULL);
    let material =
        Material { density: KilogramsPerCubicMeter::new(MASS / (HULL.x * HULL.y * HULL.z)), ..Material::STEEL };
    let body = world.add_body(&BodyDesc::dynamic(shape, material, Pose::at(at))).ok()?;
    let half = DVec3::Z * (0.5 * WIDTH);
    let ends = [EDGE - half, EDGE + half];
    let blade = Blade::new(world, (body, id), ends, Radians::new(RAKE.to_radians()), Meters::new(HEIGHT)).ok()?;
    let mut shoes = Vec::new();
    for (track, z) in [-GAUGE, GAUGE].into_iter().enumerate() {
        for j in 0..SHOES {
            let x = (f64::from(j) - 0.5 * f64::from(SHOES - 1)) * SHOE[0];
            let number = id * 100 + 1 + u32::try_from(track).ok()? * SHOES + j;
            let local = DVec3::new(x, -0.5 * HULL.y, z);
            shoes.push(Shoe::new(world, (body, number), local, SHOE.map(Meters::new)).ok()?);
        }
    }
    let drive = [
        row(world, body, at, DVec3::X, DVec3::ZERO)?,
        row(world, body, at, DVec3::Z, DVec3::ZERO)?,
        row(world, body, at, DVec3::ZERO, DVec3::Y)?,
    ];
    Some(Dozer { line, body, blade, shoes, drive, leg: 0, way: 1.0, anchor: 0.0, up: 0.0 })
}

/// An ideal drive's row on `body` through `at`: a force along `force` or a moment about `moment`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}

/// Scene T3 at scale `k`.
#[must_use]
pub fn scene(k: u32) -> Site {
    let mut world = World::new(Settings::default());
    let lines: Vec<f64> = (0..k.max(1)).map(|j| SPACING * f64::from(j)).collect();
    let map = ground();
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    for (id, line) in (1u32..).zip(&lines) {
        if let Some(d) = dozer(&mut world, &map, id, *line) {
            machines.push(Box::new(d));
        }
    }
    let mut terrain = Terrain::new(map);
    let placed = heap(&mut terrain, &lines);
    Site::new(world, terrain, Weather::default(), machines).with_placed(placed)
}

/// `n` as an `f64` (exact for the heights here).
pub(crate) fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
