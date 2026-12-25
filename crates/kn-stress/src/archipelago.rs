//! Physics plan P1 in the engine: a scene's machines stepped as islands, each a stage of its own whose whole frame
//! is one task on the thread pool, joined into one stage when they may meet.
//!
//! Before each frame every moving body's box is grown by how far its island's fastest point could go in the frame (its
//! speed now, and [`SURGE`] of acceleration on top) and by half [`MARGIN`], and marked in a grid of [`CELL`] cells;
//! islands that mark a cell in common are joined (`World::absorb`, `Stage::absorb`) before the frame is stepped. Two
//! grown boxes that overlap share the cell of any point they share, so no contact two islands could make in the frame
//! is missed: two bodies further apart than the contact search's reach find no contact, in one world or two. (One box
//! round each island would not do: a machine's jib reaches over its neighbour's carrier, far above it.) After the
//! frame, islands whose boxes came within [`MARGIN`] anyway (a body pushed harder than [`SURGE`]) are counted as late
//! and joined; a late join is the one place the islands depart from one shared world, and the count says whether it
//! happened.
//!
//! Joined, two islands go on bit for bit as one world that held both from the start would (`kn-physics`,
//! `tests/absorb.rs`), its bodies in the order they were joined. Islands never split again here: a joined island
//! stays one task.

use std::time::Instant;

use rayon::prelude::*;

use kn_math::DVec3;
use kn_physics::{Absorbed, Extent};

use crate::Part;
use crate::scene::{Info, Scene};
use crate::stage::{Split, Stage};

/// Room kept between two islands' grown boxes, m: well past the contact search's reach (its speculative margin and
/// the enlarged boxes of the broad phase are centimetres).
pub const MARGIN: f64 = 0.5;
/// The grid's cell, m.
pub const CELL: f64 = 2.0;
/// The acceleration any point is allowed on top of its speed in a frame, m/s²: some ten times the ground's pull.
pub const SURGE: f64 = 100.0;

/// A part an island can carry: one that can be renumbered when its island is taken into another.
pub trait Movable: Part {
    /// Renumbers what it holds of its stage, the stage taken into another after `nets` scalar networks and `ac` AC
    /// networks (`Stage::absorb`), its world's ids as `ids` says.
    fn renumber(&mut self, nets: usize, ac: usize, ids: &Absorbed);
}

/// One island: a stage and the parts on it.
pub struct Island {
    /// The stage.
    pub stage: Stage,
    /// The parts, each controlling its own network.
    pub parts: Vec<Box<dyn Movable>>,
    steps: u64,
}

impl Island {
    /// An island of `parts` on `stage`, not yet stepped.
    #[must_use]
    pub fn new(stage: Stage, parts: Vec<Box<dyn Movable>>) -> Self {
        Self { stage, parts, steps: 0 }
    }

    pub(crate) fn step(&mut self) -> Split {
        let t = crate::time_of(self.steps, self.stage.dt);
        let mut event = false;
        let started = Instant::now();
        let tick = self.stage.tick(self.steps);
        for p in &mut self.parts {
            if p.each_step() {
                event |= p.control(&mut self.stage, t, self.steps);
            } else if let Some(tick) = tick {
                event |= p.control(&mut self.stage, t, tick);
            }
        }
        let control = started.elapsed().as_secs_f64() * 1e3;
        self.steps += 1;
        let mut split = self.stage.step();
        split.event |= event;
        split.control = control;
        split
    }
}

/// A scene's islands.
pub struct Archipelago {
    /// The islands, in the order they were made (a joined island in its first member's place).
    pub islands: Vec<Island>,
    /// Joins made before a frame, from the grown boxes.
    pub joins: u32,
    /// Joins made after a frame, for boxes that met unforeseen (see the module documentation).
    pub late: u32,
    /// Joins refused (`World::absorb`'s errors): the two go on apart.
    pub refused: u32,
    /// Frames stepped.
    pub frames: u32,
    /// The frame before which the last join was made (0 also when the islands were made).
    pub last_join: u32,
}

impl Archipelago {
    /// The islands, joined at once where they are within [`MARGIN`] of each other.
    #[must_use]
    pub fn new(islands: Vec<Island>) -> Self {
        let mut a = Self { islands, joins: 0, late: 0, refused: 0, frames: 0, last_join: 0 };
        a.joins += a.join(|_| 0.0);
        a
    }

    /// One frame of `steps` steps; its wall time, ms.
    pub fn frame(&mut self, steps: u32) -> f64 {
        self.frame_split(steps).0
    }

    /// One frame of `steps` steps: its wall time (ms) and a solver split scaled to that wall time.
    pub fn frame_split(&mut self, steps: u32) -> (f64, Split) {
        let start = Instant::now();
        let t = f64::from(steps) * self.islands.first().map_or(0.0, |i| i.stage.dt);
        let joined = self.join(|x| x.speed * t + 0.5 * SURGE * t * t);
        if joined > 0 {
            self.last_join = self.frames;
        }
        self.joins += joined;
        self.frames += 1;
        let sum = self
            .islands
            .par_iter_mut()
            .map(|i| {
                let mut acc = Split::default();
                for _ in 0..steps {
                    let s = i.step();
                    acc.physics += s.physics;
                    acc.networks += s.networks;
                    acc.coupling += s.coupling;
                    acc.control += s.control;
                    acc.event |= s.event;
                }
                acc
            })
            .reduce(Split::default, |mut a, b| {
                a.physics += b.physics;
                a.networks += b.networks;
                a.coupling += b.coupling;
                a.control += b.control;
                a.event |= b.event;
                a
            });
        self.late += self.join(|_| 0.0);
        let wall = start.elapsed().as_secs_f64() * 1e3;
        let total = sum.total();
        let split = if total > 0.0 {
            let scale = wall / total;
            Split {
                physics: sum.physics * scale,
                networks: sum.networks * scale,
                coupling: sum.coupling * scale,
                control: sum.control * scale,
                event: sum.event,
            }
        } else {
            Split { physics: wall, event: sum.event, ..Split::default() }
        };
        (wall, split)
    }

    /// Joins every pair of islands whose bodies' boxes, each grown by `reach` of its island's extent and half
    /// [`MARGIN`], may meet, each group into its first island in order; how many islands were taken in.
    fn join(&mut self, reach: impl Fn(&Extent) -> f64 + Sync) -> u32 {
        let prints: Vec<Option<Footprint>> =
            self.islands.par_iter().map(|i| Footprint::of(&i.stage.world, &reach)).collect();
        let mut sets = kn_math::UnionFind::new(prints.len());
        let mut any = false;
        for (a, x) in prints.iter().enumerate() {
            for (b, y) in prints.iter().enumerate().skip(a + 1) {
                if let (Some(x), Some(y)) = (x, y)
                    && x.meets(y)
                {
                    any |= sets.join(a, b);
                }
            }
        }
        if !any {
            return 0;
        }
        let mut joined = 0;
        let roots: Vec<usize> = (0..prints.len()).map(|i| sets.find(i)).collect();
        let mut slots: Vec<Option<Island>> = core::mem::take(&mut self.islands).into_iter().map(Some).collect();
        let mut apart = Vec::new();
        for a in 0..slots.len() {
            // A group is joined into its first island; the rest are taken by then.
            let Some(mut base) = slots.get_mut(a).and_then(Option::take) else { continue };
            let root = roots.get(a).copied();
            for b in (a + 1..slots.len()).filter(|&b| roots.get(b).copied() == root) {
                let Some(other) = slots.get_mut(b).and_then(Option::take) else { continue };
                let nets = base.stage.nets.len();
                let ac = base.stage.ac.len();
                match base.stage.absorb(other.stage) {
                    Ok(ids) => {
                        for mut p in other.parts {
                            p.renumber(nets, ac, &ids);
                            base.parts.push(p);
                        }
                        joined += 1;
                    }
                    Err((_, stage)) => {
                        self.refused += 1;
                        apart.push(Island { stage: *stage, parts: other.parts, steps: other.steps });
                    }
                }
            }
            self.islands.push(base);
        }
        self.islands.append(&mut apart);
        joined
    }
}

/// A scene stepped as whole-frame parallel islands ([`Archipelago`]).
pub struct IslandScene {
    archipelago: Archipelago,
    steps_per_frame: u32,
}

impl IslandScene {
    /// Wraps `islands`, stepping `steps_per_frame` world steps per 60 fps frame.
    #[must_use]
    pub fn new(islands: Vec<Island>, steps_per_frame: u32) -> Self {
        Self { archipelago: Archipelago::new(islands), steps_per_frame }
    }
}

impl Scene for IslandScene {
    /// On the global pool's threads whatever pool the calling thread is in (`kn_physics::wide`; decisions §57).
    fn step(&mut self) -> Split {
        kn_physics::wide(|| self.archipelago.frame_split(1).1)
    }

    fn step_frame(&mut self) -> (f64, Split) {
        let per = self.steps_per_frame.max(1);
        kn_physics::wide(|| self.archipelago.frame_split(per))
    }

    fn stages(&self) -> Vec<&Stage> {
        self.archipelago.islands.iter().map(|i| &i.stage).collect()
    }

    fn stages_mut(&mut self) -> Vec<&mut Stage> {
        self.archipelago.islands.iter_mut().map(|i| &mut i.stage).collect()
    }

    fn info(&self) -> Info {
        let mut info = Info { steps_per_frame: self.steps_per_frame, ..Info::default() };
        for island in &self.archipelago.islands {
            for p in &island.parts {
                let (b, j, l, c) = p.counts();
                info.bodies += b;
                info.joints += j;
                info.loops += l;
                info.couplings += c;
            }
            let (nodes, elements) = island.stage.network_size();
            info.nodes += nodes;
            info.elements += elements;
            info.networks += island.stage.nets.len() + island.stage.ac.len();
            let (parts, real) = island.stage.world.moving_parts();
            info.moving[0] += parts;
            info.moving[1] += real;
        }
        info
    }

    fn status(&self) -> String {
        let mut parts = Vec::new();
        let (mut fails, mut unconverged) = (0_u32, 0_u32);
        for island in &self.archipelago.islands {
            for p in &island.parts {
                let s = p.status(&island.stage);
                if !s.is_empty() {
                    parts.push(s);
                }
            }
            let (f, u) = island.stage.solve_faults();
            fails += f;
            unconverged += u;
        }
        let mut out = crate::scene::told(&parts);
        if fails + unconverged > 0 {
            out.push_str(&format!(" [solves failed {fails}, unconverged {unconverged}]"));
        }
        out
    }
}

/// Where an island's bodies may reach in a frame: its extent and the grid cells its bodies' grown boxes mark.
struct Footprint {
    extent: Extent,
    grow: f64,
    /// The cells, sorted.
    cells: Vec<[u64; 3]>,
}

impl Footprint {
    fn of(world: &kn_physics::World, reach: &impl Fn(&Extent) -> f64) -> Option<Self> {
        let extent = world.extent()?;
        let grow = reach(&extent) + 0.5 * MARGIN;
        // A cell is named by its whole-number coordinates (each the floor of the position over the cell), kept as
        // their floats' bits: whole numbers are exact in a float, and the names are only compared.
        let cell = |x: f64| libm::floor(x / CELL) + 0.0;
        let span = |lo: f64, hi: f64| {
            let (first, last) = (cell(lo), cell(hi));
            core::iter::successors(Some(first), move |&c| Some(c + 1.0).filter(|&n| n <= last))
        };
        let mut cells = Vec::new();
        for [min, max] in world.moving_boxes() {
            let (lo, hi) = (min - DVec3::splat(grow), max + DVec3::splat(grow));
            // A body whose pose is not finite (a fault, counted by the world) marks nothing.
            if !(lo.is_finite() && hi.is_finite()) {
                continue;
            }
            for x in span(lo.x, hi.x) {
                for y in span(lo.y, hi.y) {
                    for z in span(lo.z, hi.z) {
                        cells.push([x.to_bits(), y.to_bits(), z.to_bits()]);
                    }
                }
            }
        }
        cells.sort_unstable();
        cells.dedup();
        Some(Self { extent, grow, cells })
    }

    /// Whether the two may meet: their extents, grown, overlap, and they mark a cell in common.
    fn meets(&self, other: &Self) -> bool {
        if !self.extent.near(&other.extent, self.grow + other.grow) {
            return false;
        }
        let (mut i, mut j) = (0, 0);
        while let (Some(a), Some(b)) = (self.cells.get(i), other.cells.get(j)) {
            match a.cmp(b) {
                core::cmp::Ordering::Less => i += 1,
                core::cmp::Ordering::Greater => j += 1,
                core::cmp::Ordering::Equal => return true,
            }
        }
        false
    }
}
