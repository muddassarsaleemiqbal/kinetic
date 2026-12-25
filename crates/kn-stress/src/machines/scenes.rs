//! The machines' monster scenes that need no traction (`machines.md` §5.1; `docs/decisions.md` §305, §311), each at a
//! scale, timed frame by frame against §5.2's budgets.
//!
//! - **M1**, engines and drivelines on stands ([`fleet`]): MECH-05's diesel on its governor into DT-04's powershift
//!   and a flywheel, each taking a load step every 2 s, staggered.
//! - **M3**, gensets on one bus ([`crate::machines::farm`]): every set closed and sharing over the load-share line,
//!   taking 0 → 60 %, 60 → 100 % and 100 → 0 % steps of the farm's rating.
//! - **M4**, tractors and loaders on the ground ([`ground`], plan 1.19): half tractors ploughing loam and stepping
//!   their groups under load, half loaders through converters dragging a blade. The stand's version ([`fleet`]'s
//!   [`fleet::Mix::Machines`]) is kept for its test.
//! - **M5**, the yard ([`yard`]): EV packs cell by cell, cold-crank rigs at −18 °C, and tank wagons on rails braked
//!   by their air brakes (plan 1.19).
//!
//! M2 (10,000 motors) was measured at the network (§201) and is not rebuilt here.
//!
//! A frame's time is split as `machines.md` §5.2 asks, as near as the code allows: **machines**, the models' own steps
//! (engines, alternators with their regulators and links, packs, tanks); **total**, the whole step with the world's
//! (M1's drivelines' parts, each beside its engine, count with the machines) and the networks' solves.

use crate::soak::{Soak, Soaked};

pub mod fleet;
pub mod ground;
pub mod yard;

use std::time::Instant;

use fleet::{Fleet, Mix};
use ground::Ground;
use yard::Yard;

use crate::Hasher;
use crate::machines::farm::{Farm, Sharing};
use crate::save::{RoundTrip, Whole, go_on, part};

/// The machine scenes built here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MachineKind {
    /// M1: 1,000 engines and drivelines.
    Engines,
    /// M3: 20 paralleled gensets.
    Gensets,
    /// M4: 10 tractors and 10 heavy machines.
    Machines,
    /// M5: 100 EV packs, 100 cold-crank rigs, 20 tank wagons.
    Yard,
}

/// A scene's budget (`machines.md` §5.2), ms a 60 fps frame of four steps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Budget {
    /// Machines core, average and worst at 1×.
    pub machines: (f64, f64),
    /// The whole simulation, average and worst at 1×.
    pub total: (f64, f64),
    /// Machines core, average at 2×, 4× and 8×.
    pub scaled: [f64; 3],
    /// The process's peak resident memory at 1× and 8×, MB.
    pub ram: (f64, f64),
}

impl MachineKind {
    /// All four, in order.
    pub const ALL: [Self; 4] = [Self::Engines, Self::Gensets, Self::Machines, Self::Yard];

    /// Its name, M1 to M5.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Engines => "M1",
            Self::Gensets => "M3",
            Self::Machines => "M4",
            Self::Yard => "M5",
        }
    }

    /// The scene named `name` (M1, M3, M4 or M5).
    #[must_use]
    pub fn by_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|k| k.name().eq_ignore_ascii_case(name))
    }

    /// Its budget.
    #[must_use]
    pub const fn budget(self) -> Budget {
        match self {
            Self::Engines => {
                Budget { machines: (1.2, 2.2), total: (5.5, 9.0), scaled: [2.4, 4.9, 9.8], ram: (140.0, 900.0) }
            }
            Self::Gensets => {
                Budget { machines: (0.4, 0.9), total: (2.5, 5.0), scaled: [0.8, 1.7, 3.5], ram: (60.0, 350.0) }
            }
            Self::Machines => {
                Budget { machines: (0.8, 1.6), total: (5.0, 8.5), scaled: [1.6, 3.3, 6.7], ram: (110.0, 750.0) }
            }
            Self::Yard => {
                Budget { machines: (0.5, 1.0), total: (3.0, 5.5), scaled: [1.0, 2.1, 4.3], ram: (80.0, 500.0) }
            }
        }
    }

    /// Builds it at `scale` times its size at 1×. `None` if a machine cannot be built.
    #[must_use]
    pub fn build(self, scale: usize) -> Option<MachineScene> {
        let k = scale.max(1);
        Some(match self {
            Self::Engines => MachineScene::Fleet(Box::new(Fleet::new(Mix::Engines, 1000 * k)?)),
            Self::Machines => MachineScene::Ground(Box::new(Ground::new(10 * k, 10 * k)?)),
            Self::Gensets => MachineScene::Gensets(Box::new(Gensets::new(20 * k)?)),
            Self::Yard => MachineScene::Yard(Box::new(Yard::new(100 * k, 100 * k, 20 * k)?)),
        })
    }
}

/// A frame's time, ms: the machines' share and the whole.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Split {
    /// The machines' own models.
    pub machines: f64,
    /// The whole frame.
    pub total: f64,
}

/// M3: a farm of sets all on the bus, sharing over the load-share line, stepping its load every 5 s round a cycle.
pub struct Gensets {
    farm: Farm,
    steps: u32,
}

/// M3's load cycle, a fraction of the farm's rating: none, then 60 %, 100 %, none, each for 5 s.
const CYCLE: [f64; 3] = [0.6, 1.0, 0.0];
/// Steps between load steps: 5 s.
const EVERY: u32 = 1200;

impl Gensets {
    /// `count` sets, all closed. `None` if a set cannot be built.
    #[must_use]
    pub fn new(count: usize) -> Option<Self> {
        let mut farm = Farm::fleet(count)?;
        farm.set_sharing(Sharing::Line);
        Some(Self { farm, steps: 0 })
    }

    /// The farm, for reading.
    #[must_use]
    pub const fn farm(&self) -> &Farm {
        &self.farm
    }

    /// One 60 fps frame: four steps, timed.
    pub fn frame(&mut self) -> Split {
        let mut split = Split::default();
        for _ in 0..4 {
            self.steps += 1;
            if self.steps.is_multiple_of(EVERY) {
                let at = usize::try_from((self.steps / EVERY - 1) % 3).unwrap_or(0);
                self.farm.set_load(CYCLE.get(at).copied().unwrap_or(0.0));
            }
            let start = Instant::now();
            let solve = self.farm.step_timed();
            let total = start.elapsed().as_secs_f64();
            split.machines += (total - solve) * 1e3;
            split.total += total * 1e3;
        }
        split
    }

    /// Its save: its farm's and its steps.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.farm.save()?, self.steps), "the gensets")
    }

    /// Reads [`Self::save`]'s bytes back into a scene of as many sets.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (farm, steps): (Vec<u8>, u32) = part::read(bytes, "the gensets")?;
        self.farm.load(&farm)?;
        self.steps = steps;
        Ok(())
    }
}

/// A built scene.
pub enum MachineScene {
    /// M1 (boxed: a stand's world is large).
    Fleet(Box<Fleet>),
    /// M4 on the ground (boxed: a field's world and terrain are large).
    Ground(Box<Ground>),
    /// M3 (boxed, as the others are).
    Gensets(Box<Gensets>),
    /// M5 (boxed: its siding's world is large).
    Yard(Box<Yard>),
}

impl MachineScene {
    /// One 60 fps frame: four steps, timed.
    pub fn frame(&mut self) -> Split {
        match self {
            Self::Fleet(f) => f.frame(),
            Self::Ground(g) => g.frame(),
            Self::Gensets(g) => g.frame(),
            Self::Yard(y) => y.frame(),
        }
    }
}

impl Whole for MachineScene {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    /// The hash of its whole save: every bit of its state.
    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        match self.save() {
            Ok(bytes) => h.bytes(&bytes),
            Err(e) => h.text(&e),
        }
        h.finish()
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        match self {
            Self::Fleet(f) => f.save(),
            Self::Ground(g) => g.save(),
            Self::Gensets(g) => g.save(),
            Self::Yard(y) => y.save(),
        }
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        match self {
            Self::Fleet(f) => f.load(bytes),
            Self::Ground(g) => g.load(bytes),
            Self::Gensets(g) => g.load(bytes),
            Self::Yard(y) => y.load(bytes),
        }
    }
}

/// [`crate::save::go_on`] for `kind` at `scale`: saved after `before` frames and run `after` more; `None` if it cannot
/// be built.
#[must_use]
pub fn round_trip(kind: MachineKind, scale: usize, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    Some(go_on(kind.build(scale)?, kind.build(scale)?, before, after).map_err(|e| format!("{}: {e}", kind.name())))
}

/// The scene's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: MachineKind, scale: usize, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut scene = kind.build(scale)?;
            for _ in 0..frames {
                let _ = scene.frame();
            }
            Some(Whole::hash(&scene))
        })
    })
}

/// What a run measured, ms a frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Measured {
    /// The machines' share: average and worst.
    pub machines: (f64, f64),
    /// The whole: average and worst.
    pub total: (f64, f64),
    /// The process's peak resident memory after the run, MB, where the system reports it.
    pub peak_mb: Option<f64>,
}

/// Builds `kind` at `scale`, runs `warm` frames, then times `frames`. `None` if it cannot be built.
#[must_use]
pub fn measure(kind: MachineKind, scale: usize, warm: u32, frames: u32) -> Option<Measured> {
    let mut scene = kind.build(scale)?;
    for _ in 0..warm {
        scene.frame();
    }
    let mut m = Measured::default();
    for _ in 0..frames {
        let s = scene.frame();
        m.machines = (m.machines.0 + s.machines, m.machines.1.max(s.machines));
        m.total = (m.total.0 + s.total, m.total.1.max(s.total));
    }
    let n = f64::from(frames.max(1));
    (m.machines.0, m.total.0) = (m.machines.0 / n, m.total.0 / n);
    m.peak_mb = peak_mb();
    Some(m)
}

/// Builds `kind` at `scale` and steps it for as long as `want` says, for the quality gate's long runs (row S3):
/// its stretches' frames, average and worst frame and memory as each ended. `None` for a scene not built yet.
#[must_use]
pub fn soak(kind: MachineKind, scale: usize, want: &Soak) -> Option<Soaked> {
    let mut scene = kind.build(scale)?;
    Some(crate::soak::soak(want, || crate::soak::Frame::plain(scene.frame().total)))
}

/// The process's peak resident set, MB, from `/proc/self/status` (Linux); `None` elsewhere.
fn peak_mb() -> Option<f64> {
    let status = std::fs::read_to_string("/proc/self/status").ok()?;
    let line = status.lines().find(|l| l.starts_with("VmHWM:"))?;
    let kb: f64 = line.split_whitespace().nth(1)?.parse().ok()?;
    Some(kb / 1024.0)
}

#[cfg(test)]
mod tests;
