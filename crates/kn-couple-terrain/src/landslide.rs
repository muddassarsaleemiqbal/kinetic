//! A hillside whose soil slides once rain has filled it, runs down as a debris flow and lies where it stops (`terrain.md` §3.10): on a road, against a house, round a car. Or one whose snow
//! does, as an avalanche ([`Landslide::snow`]): it lets go when its caller says so ([`Landslide::release`]).
//!
//! - **Until it goes** the ground is as it was, and only the water in it rises ([`Hillside`]).
//! - **As it goes** all its soil, or its whole snow cover, is cut out of the bank down to the firm ground, to the tick, and becomes a flow over squares half a metre wide ([`Debris`]); what stands in its way it pushes and
//!   lifts ([`Landslide::push`]).
//! - **Once it lies still** the same soil is laid down loose where it came to lie, each square its share by how deep it is there, and is ground like any other: it slumps to its own slope, bears
//!   wheels badly, and has to be dug away.
//!
//! While it runs the soil is with the slide and not on the ground, so other machines drive through it as through air but for its push; it is over in under a minute.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, Shape, World};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Debris, Hillside, Ledger, Runs, SoilKind};
use kn_terrain_world::{CellPos, UNIT, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Seconds};

use crate::cutter::{f64_of, whole};

/// A square's side, m, and how many of the ground's cells that is.
const SQUARE: Meters = Meters::new(0.5);
const CELLS: i64 = 4;
/// What lies thinner than this is swept up with the rest where the soil is laid down, m.
const SPRAY: f64 = 0.02;
/// How hard it pushes on what stands in it: the drag coefficient of a square block in water and debris (FEMA P-55, 2011, table 8-2: 2.0).
const DRAG: f64 = 2.0;
/// How long it has to get going before it can be found lying still.
const STARTS: Seconds = Seconds::new(2.0);
/// How dense snow is that runs as an avalanche's core, kg/m³ (SLF's RAMMS reckons with 300).
const RUNNING: f64 = 300.0;
/// Gravity, m/s².
const G: f64 = 9.806_65;

/// How far it has come.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
enum Stage {
    /// It stands.
    #[default]
    Stands,
    /// It runs.
    Runs(Debris),
    /// It lies still and is being laid down.
    Settles(Debris),
    /// It is ground again.
    Lies,
}

/// What a person asks of a slide.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Going {
    /// The hillside stands.
    #[default]
    Stands,
    /// It runs.
    Runs,
    /// It lies where it stopped.
    Lies,
}

/// A piece of hillside, and the ground below that it may come to lie on.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Landslide {
    id: u32,
    /// The hillside's soil and water; none where it is its snow that goes.
    pub hill: Option<Hillside>,
    /// Whether it has been told to go.
    loosed: bool,
    /// What it runs like.
    runs: Runs,
    /// The low corner's cell of all the ground it may reach, and how many squares that is along x and z.
    corner: [i64; 2],
    count: [usize; 2],
    /// The squares whose soil goes.
    goes: Vec<bool>,
    stage: Stage,
    /// The soil that runs.
    soil: Ledger,
    /// How long it has run.
    ran: Seconds,
}

impl Landslide {
    /// Numbered `id` in the terrain's commits, over `count` squares of half a metre from the one with its low corner at `corner`, m; the soil of the squares whose middle `slides` says goes
    /// when `hill` no longer holds.
    #[must_use]
    pub fn new(
        id: u32,
        corner: (Meters, Meters),
        count: [usize; 2],
        hill: Hillside,
        slides: impl Fn(f64, f64) -> bool,
    ) -> Self {
        Self::of((id, Some(hill), Runs::DEBRIS), corner, count, slides)
    }

    /// The same for the snow cover of those squares, which goes when it is told to.
    #[must_use]
    pub fn snow(id: u32, corner: (Meters, Meters), count: [usize; 2], slides: impl Fn(f64, f64) -> bool) -> Self {
        Self::of((id, None, Runs::SNOW), corner, count, slides)
    }

    fn of(
        (id, hill, runs): (u32, Option<Hillside>, Runs),
        corner: (Meters, Meters),
        count: [usize; 2],
        slides: impl Fn(f64, f64) -> bool,
    ) -> Self {
        let from = CellPos::under(corner.0, corner.1);
        let mut out = Self {
            id,
            hill,
            loosed: false,
            runs,
            corner: [from.x, from.z],
            count,
            goes: Vec::new(),
            stage: Stage::Stands,
            soil: Ledger::new(),
            ran: Seconds::new(0.0),
        };
        let squares: Vec<(usize, usize)> = out.squares().collect();
        out.goes = squares.into_iter().map(|(i, j)| out.middle(i, j)).map(|[x, z]| slides(x, z)).collect();
        out
    }

    fn squares(&self) -> impl Iterator<Item = (usize, usize)> + use<> {
        let [wide, long] = self.count;
        (0..long).flat_map(move |j| (0..wide).map(move |i| (i, j)))
    }

    /// The square `(i, j)`'s low corner's cell.
    fn cell(&self, i: usize, j: usize) -> CellPos {
        let along = |n: usize| i64::try_from(n).unwrap_or(0) * CELLS;
        CellPos::new(self.corner[0] + along(i), self.corner[1] + along(j))
    }

    /// The square `(i, j)`'s middle, m.
    #[must_use]
    pub fn middle(&self, i: usize, j: usize) -> [f64; 2] {
        let cell = self.cell(i, j);
        [cell.x, cell.z].map(|n| (f64_of(n) / f64_of(CELLS) + 0.5) * SQUARE.value())
    }

    /// The square that holds the point `(x, z)`.
    fn under(&self, x: f64, z: f64) -> Option<(usize, usize)> {
        let cell = CellPos::under(Meters::new(x), Meters::new(z));
        let place =
            |n: i64, from: i64, most: usize| usize::try_from((n - from).div_euclid(CELLS)).ok().filter(|n| *n < most);
        Some((place(cell.x, self.corner[0], self.count[0])?, place(cell.z, self.corner[1], self.count[1])?))
    }

    /// Its cells.
    fn cells(&self, i: usize, j: usize) -> impl Iterator<Item = CellPos> + use<> {
        let from = self.cell(i, j);
        (0..CELLS).flat_map(move |z| (0..CELLS).map(move |x| CellPos::new(from.x + x, from.z + z)))
    }

    /// How far it has come.
    #[must_use]
    pub const fn going(&self) -> Going {
        match self.stage {
            Stage::Stands => Going::Stands,
            Stage::Runs(_) | Stage::Settles(_) => Going::Runs,
            Stage::Lies => Going::Lies,
        }
    }

    /// The flow while it runs, with [`Self::middle`] for where its squares are.
    #[must_use]
    pub const fn flow(&self) -> Option<&Debris> {
        match &self.stage {
            Stage::Runs(flow) | Stage::Settles(flow) => Some(flow),
            _ => None,
        }
    }

    /// How deep what runs lies over the point `(x, z)`, m.
    #[must_use]
    pub fn deep(&self, x: f64, z: f64) -> Meters {
        let flow = self.flow().zip(self.under(x, z));
        flow.map_or(Meters::new(0.0), |(flow, (i, j))| flow.depth(i, j))
    }

    /// What runs, to draw: a slab to each square metre of it, by the square's own number, where its middle is and how it leans with the flow's face, and its size. Each is let into the ground a little. Where the flow
    /// thins out it goes down into the ground, so that none comes or goes while it is seen.
    #[must_use]
    pub fn slabs(&self) -> Vec<(usize, Pose, DVec3)> {
        const SUNK: f64 = 0.2;
        /// The depth it is seen whole at, and how far under the ground its top is where there is none of it, m.
        const WHOLE: f64 = 0.12;
        const UNDER: f64 = 0.2;
        let Some(flow) = self.flow() else { return Vec::new() };
        let slab = |(i, j): (usize, usize)| {
            let corners = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)];
            let deep = corners.map(|(i, j)| flow.depth(i, j).value()).into_iter().sum::<f64>() / 4.0;
            let [a, b, c, d] = corners.map(|(i, j)| flow.ground(i, j).unwrap_or(0.0) + flow.depth(i, j).value());
            // The front of a flow is steep: a slab leans with it no further than half upright.
            let leans = [b + d - a - c, c + d - a - b].map(|rise| (0.5 * rise / SQUARE.value()).clamp(-1.0, 1.0));
            let up = DVec3::new(-leans[0], 1.0, -leans[1]).normalize();
            let [x, z] = self.middle(i, j).map(|m| m + 0.5 * SQUARE.value());
            let hidden = UNDER * (1.0 - deep / WHOLE).max(0.0);
            let top = DVec3::new(x, 0.25 * (a + b + c + d) - hidden, z);
            let size = DVec3::new(
                2.0 * SQUARE.value() * kn_math::det::hypot(leans[0], 1.0),
                deep + SUNK,
                2.0 * SQUARE.value() * kn_math::det::hypot(leans[1], 1.0),
            );
            let lies = Pose::new(top - up * (0.5 * size.y), DQuat::from_rotation_arc(DVec3::Y, up));
            (deep > 0.0).then_some((i / 2 + j / 2 * self.count[0], lies, size))
        };
        self.squares().filter(|(i, j)| i % 2 == 0 && j % 2 == 0).filter_map(slab).collect()
    }

    /// The soil that runs.
    #[must_use]
    pub const fn carried(&self) -> Ledger {
        self.soil
    }

    /// `dt` of `rain` on the hillside: what runs off it.
    pub fn rains(&mut self, rain: MetersPerSecond, dt: Seconds) -> MetersPerSecond {
        self.hill.as_mut().map_or(rain, |hill| hill.rains(rain, dt))
    }

    /// Tells it to go with its next commits, whether it still holds or not.
    pub const fn release(&mut self) {
        self.loosed = true;
    }

    /// `dt` of its running.
    pub fn step(&mut self, dt: Seconds) {
        // Its soil is with it from the terrain's step after its commits.
        if self.soil.total() == 0 {
            return;
        }
        if let Stage::Runs(flow) = &mut self.stage {
            flow.step(dt);
            self.ran += dt;
            if self.ran > STARTS && !flow.runs() {
                self.stage = Stage::Settles(flow.clone());
            }
        }
    }

    /// Takes in the soil the terrain cut for its number.
    pub fn fill(&mut self, id: u32, soil: &mut Ledger) -> bool {
        id == self.id && self.soil.absorb(soil)
    }

    /// Its own changes to the ground: the soil cut out as it goes, and laid down once it lies still.
    pub fn commits(&mut self, ground: &Ground) -> Vec<Commit> {
        match core::mem::take(&mut self.stage) {
            Stage::Stands if self.loosed || self.hill.is_some_and(|hill| hill.holds() < 1.0) => {
                let (flow, cuts) = self.lets_go(ground);
                self.stage = Stage::Runs(flow);
                cuts
            }
            Stage::Settles(flow) => {
                self.stage = Stage::Lies;
                self.lays(&flow)
            }
            other => {
                self.stage = other;
                Vec::new()
            }
        }
    }

    /// Commits of its own, in order.
    fn numbered(&self, edits: impl Iterator<Item = Edit>) -> Vec<Commit> {
        (0..).zip(edits).map(|(sub, edit)| Commit { body: self.id, sub, edit }).collect()
    }

    /// The flow as it starts, and the cuts it starts by.
    fn lets_go(&self, ground: &Ground) -> (Debris, Vec<Commit>) {
        let square = f64_of(CELLS * CELLS);
        let top = |cell: CellPos| f64_of(ground.solid_units(cell)) * UNIT.value() + ground.loose_deep(cell).value();
        let high = |i: usize, j: usize| self.cells(i, j).map(top).sum::<f64>() / square;
        let mut flow = Debris::new(SQUARE, self.count, self.runs, high);
        let bank = self.hill.map(|hill| whole(hill.deep.value() / UNIT.value()));
        let mut cuts = Vec::new();
        for ((i, j), _) in self.squares().zip(&self.goes).filter(|(_, goes)| **goes) {
            let mut taken = 0.0;
            for cell in self.cells(i, j) {
                let Some(deep) = bank else {
                    let cover = ground.snow(cell);
                    if cover.mm > 0 {
                        taken += cover.mass().value() / RUNNING;
                        cuts.push(Edit::Clear { cell, leave: Meters::new(0.0), to: cell });
                        cuts.push(Edit::Scoop { cell, floor: ground.solid_units(cell), part: u16::MAX });
                    }
                    continue;
                };
                // No deeper than the rock.
                let units = ground.cut_ticks(cell, deep).map_or(0, |(units, _)| units);
                if units > 0 {
                    taken += f64_of(units) * UNIT.value();
                    cuts.push(Edit::Cut { cell, units });
                }
            }
            flow.slides(i, j, Meters::new(taken / square));
        }
        (flow, self.numbered(cuts.into_iter()))
    }

    /// The soil laid down where `flow` has come to lie, to the last tick.
    fn lays(&mut self, flow: &Debris) -> Vec<Commit> {
        let lies: Vec<((usize, usize), f64)> =
            self.squares().map(|(i, j)| ((i, j), flow.depth(i, j).value())).filter(|(_, h)| *h > SPRAY).collect();
        let mut left: f64 = lies.iter().map(|(_, h)| h).sum::<f64>() * f64_of(CELLS * CELLS);
        let mut drops = Vec::new();
        let mut soil = core::mem::take(&mut self.soil);
        for ((i, j), h) in lies {
            for cell in self.cells(i, j) {
                let part = if left > 1.5 * h { ticks(h / left * float(soil.total())) } else { soil.total() };
                let part = soil.take(part.min(soil.total()));
                left -= h;
                for kind in SoilKind::ALL {
                    if let Ok(ticks) = u32::try_from(part.ticks(kind))
                        && ticks > 0
                    {
                        drops.push(Edit::Deposit { cell, kind, ticks });
                    }
                }
            }
        }
        self.numbered(drops.into_iter())
    }

    /// How dense what runs is.
    fn density(&self, flow: &Debris) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(self.soil.mass().value() / flow.volume().max(1e-9))
    }

    /// Pushes `body`, a box, with what runs round it, and lifts it by what it displaces: the force it put on it, N.
    pub fn push(&self, world: &mut World, body: BodyId) -> DVec3 {
        let (Stage::Runs(flow), Some(pose), Some(Shape::Box { half_extents: half })) =
            (&self.stage, world.pose(body), world.shape(body))
        else {
            return DVec3::ZERO;
        };
        let Some((v, _)) = world.velocity(body) else { return DVec3::ZERO };
        // Its box on the map, and the flow under it, looked at in places no more than a square apart: one at the least, in a wall thinner than a square.
        let sides = [DVec3::X * half.x, DVec3::Y * half.y, DVec3::Z * half.z].map(|h| pose.rotation * h);
        let reach = sides.iter().fold(DVec3::ZERO, |sum, h| sum + h.abs());
        let (low, tall) = (pose.position.y - reach.y, 2.0 * reach.y);
        let (mut wets, mut goes, mut squares) = (0.0, DVec3::ZERO, 0.0);
        let from = pose.position - reach;
        let steps = |long: f64| {
            let count = (1_u32..).take_while(|n| f64::from(*n) * SQUARE.value() < 2.0 * long).last().unwrap_or(0) + 1;
            (0..count).map(|n| (f64::from(n) + 0.5) / f64::from(count) * 2.0 * long).collect::<Vec<_>>()
        };
        for dx in steps(reach.x) {
            for dz in steps(reach.z) {
                squares += 1.0;
                let Some((i, j)) = self.under(from.x + dx, from.z + dz) else { continue };
                let Some(ground) = flow.ground(i, j) else { continue };
                let wet = (ground + flow.depth(i, j).value() - low.max(ground)).clamp(0.0, tall);
                let [u, w] = flow.speed(i, j).map(MetersPerSecond::value);
                wets += wet;
                goes += DVec3::new(u, 0.0, w) * wet;
            }
        }
        if wets <= 0.0 {
            return DVec3::ZERO;
        }
        let (wet, past) = (wets / f64::max(squares, 1.0), goes / wets - DVec3::new(v.x, 0.0, v.z));
        let way = past.normalize_or_zero();
        let across = DVec3::Y.cross(way);
        let front = 2.0 * sides.iter().map(|h| h.dot(across).abs()).sum::<f64>();
        let density = self.density(flow).value();
        // No more than brings it to the flow's own speed in the step.
        let step = world.settings().step.value();
        let most = world.moving_mass(body).map_or(f64::INFINITY, |mass| mass.value() * past.length() / step);
        let drag = way * (0.5 * DRAG * density * front * wet * past.length_squared()).min(most);
        // By what of its box is under, however it lies.
        let under = 8.0 * half.x * half.y * half.z * wet / tall.max(1e-9);
        let lift = DVec3::Y * (density * G * under);
        let force = drag + lift;
        world.apply_force(body, force, DVec3::new(pose.position.x, low + 0.5 * wet, pose.position.z));
        force
    }
}

/// `n` as a float, near enough for a share of it.
pub(crate) fn float(n: u64) -> f64 {
    let [high, low] = [n >> 32, n & 0xffff_ffff].map(|n| f64::from(u32::try_from(n).unwrap_or(0)));
    high * 4_294_967_296.0 + low
}

/// `x` whole ticks.
pub(crate) fn ticks(x: f64) -> u64 {
    u64::try_from(whole(x)).unwrap_or(0)
}

#[cfg(test)]
mod tests;
