//! The monster scenes (plan, section 17.2), their budgets (section 17.3) and how one is built by name.

use crate::Stage;
use crate::hash::Hasher;
use crate::stage::Split;

/// What a budget's average and worst measure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Per {
    /// The simulation's time in one 60 fps frame, every step and substep in it.
    Frame,
    /// One step's network time (solves, commits and ports).
    NetworkStep,
    /// One step of the world.
    WorldStep,
}

/// A scene's budget (plan, section 17.3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Budget {
    /// What the average and worst measure.
    pub per: Per,
    /// The average allowed, ms.
    pub average: f64,
    /// The worst allowed, ms, if the plan sets one.
    pub worst: Option<f64>,
    /// No frame (with a topology change, unless `every_frame`) may take longer than this, ms.
    pub hitch: Option<f64>,
    /// Whether the hitch limit holds on every frame, not only those with a topology change.
    pub every_frame: bool,
    /// Whether every network must conserve flow at every commit (the big hydraulics' 1e-12).
    pub conserve: bool,
}

/// The scenes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    /// A: one big machine, about 250 moving parts (plan, section 17.3).
    Machine,
    /// A-monster: the same machine family at about 1,000 moving parts, a stress tier: scene A's crane on a carrier of
    /// eight times its axle lines (48), 938 moving parts.
    Monster,
    /// B: twenty monster machines working at once.
    Fleet,
    /// B: a hundred pickup-scale rigs, each with its harness.
    Pickups,
    /// C: a 10,000-node DC harness, switching.
    Harness,
    /// D: a 5,000-bus three-phase grid with faults.
    Grid,
    /// E: big hydraulics at 240 Hz.
    Hydraulics,
    /// F: everything at once.
    Everything,
    /// G: a welded structure collapsing.
    Collapse,
    /// H: 10,000 loose boxes settling.
    Pile,
    /// I: a 100,000-part vehicle (plan, section 17.1a).
    Vehicle,
}

impl Kind {
    /// Every scene, in the plan's order.
    pub const ALL: [Self; 11] = [
        Self::Machine,
        Self::Monster,
        Self::Fleet,
        Self::Pickups,
        Self::Harness,
        Self::Grid,
        Self::Hydraulics,
        Self::Everything,
        Self::Collapse,
        Self::Pile,
        Self::Vehicle,
    ];

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Machine => "A-machine",
            Self::Monster => "A-monster",
            Self::Fleet => "B-fleet",
            Self::Pickups => "B-pickups",
            Self::Harness => "C-harness",
            Self::Grid => "D-grid",
            Self::Hydraulics => "E-hydraulics",
            Self::Everything => "F-everything",
            Self::Collapse => "G-collapse",
            Self::Pile => "H-pile",
            Self::Vehicle => "I-vehicle",
        }
    }

    /// Frames a run needs at least to reach its events: scene G's cascade starts about 3.5 s in, its arms pulled
    /// from 1 s, and has settled by 6 s; scene I's edit is at 2 s and its break at 3 s. At 120 frames (2 s) the bench
    /// measured neither: G's frames then cost 7.6 ms, its cascade's 23 to 80 ms.
    #[must_use]
    pub const fn event_frames(self) -> u32 {
        match self {
            Self::Collapse => 360,
            Self::Vehicle => 240,
            _ => 0,
        }
    }

    /// A scene by its short name or its letter (`a`, `b-fleet`, `B-pickups`, ...).
    #[must_use]
    pub fn by_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        Self::ALL.into_iter().find(|k| {
            let n = k.name().to_ascii_lowercase();
            n == lower || n.split('-').nth(1) == Some(lower.as_str()) || (lower.len() == 1 && n.starts_with(&lower))
        })
    }

    /// Its budget (plan, section 17.3).
    #[must_use]
    pub const fn budget(self) -> Budget {
        const fn frame(average: f64, worst: f64) -> Budget {
            Budget { per: Per::Frame, average, worst: Some(worst), hitch: None, every_frame: false, conserve: false }
        }
        match self {
            // Plan 17.3 and decisions §39 (re-set from §26–§27's 2 and 5): A at 3 ms (worst 6), A-monster at 12 ms
            // (worst 24).
            Self::Machine => frame(3.0, 6.0),
            Self::Monster => frame(12.0, 24.0),
            Self::Fleet | Self::Pickups => frame(6.0, 9.0),
            Self::Harness => Budget { per: Per::NetworkStep, worst: None, hitch: Some(16.7), ..frame(0.5, 0.0) },
            Self::Grid => Budget { per: Per::NetworkStep, worst: None, hitch: Some(16.7), ..frame(1.0, 0.0) },
            Self::Hydraulics => Budget { per: Per::NetworkStep, worst: None, conserve: true, ..frame(0.3, 0.0) },
            Self::Everything => Budget { hitch: Some(16.7), every_frame: true, ..frame(8.0, 12.0) },
            Self::Collapse => Budget { worst: None, hitch: Some(33.0), every_frame: true, ..frame(6.0, 0.0) },
            Self::Pile => Budget { per: Per::WorldStep, ..frame(4.0, 8.0) },
            // Section 17.1a: 8 ms a frame for the 100x size, no frame over 16.7 ms on an edit or a part breaking off.
            Self::Vehicle => Budget { hitch: Some(16.7), every_frame: true, ..frame(8.0, 16.7) },
        }
    }
}

/// A scene's size.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Info {
    /// Bodies.
    pub bodies: usize,
    /// Joints, loop-closing ones included.
    pub joints: usize,
    /// Joints that close a loop.
    pub loops: usize,
    /// Moving rigid parts (dynamic bodies, welded ones counted once) and real joints (every joint not a weld), as
    /// the solvers see the scene's size (`kn_physics::World::moving_parts`).
    pub moving: [usize; 2],
    /// Ratio couplings (gears).
    pub couplings: usize,
    /// Network nodes, over every network.
    pub nodes: usize,
    /// Network elements.
    pub elements: usize,
    /// Networks.
    pub networks: usize,
    /// World steps in a 60 fps frame.
    pub steps_per_frame: u32,
}

/// A monster scene.
pub trait Scene: Send + Sync {
    /// One step: its controls move, then its world and networks step.
    fn step(&mut self) -> Split;
    /// One 60 fps frame (`info().steps_per_frame` steps); multi-island scenes step every island's whole frame as one
    /// parallel task. Returns the wall time (ms) and the frame's solver split.
    fn step_frame(&mut self) -> (f64, Split) {
        let per = self.info().steps_per_frame.max(1);
        let mut sum = Split::default();
        for _ in 0..per {
            let s = self.step();
            sum.physics += s.physics;
            sum.networks += s.networks;
            sum.coupling += s.coupling;
            sum.control += s.control;
            sum.event |= s.event;
        }
        (sum.total(), sum)
    }
    /// Its world and networks (one per independent island).
    fn stages(&self) -> Vec<&Stage>;
    /// Its worlds and networks, to change (a gate's reference settings).
    fn stages_mut(&mut self) -> Vec<&mut Stage>;
    /// Its size.
    fn info(&self) -> Info;
    /// Its state, hashed.
    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        for s in self.stages() {
            s.hash_into(&mut h);
        }
        h.finish()
    }
    /// What has happened in it (fuses blown, breakers tripped, members broken), for the bench and the overlay.
    fn status(&self) -> String {
        String::new()
    }
}

/// Builds a scene at `scale` (1, 2, 4 or 8 times its size) from `seed`.
#[must_use]
pub fn build(kind: Kind, scale: u32, seed: u64) -> Box<dyn Scene> {
    let k = scale.max(1);
    match kind {
        Kind::Machine => Box::new(crate::scenes::machine::single(k, seed)),
        Kind::Monster => Box::new(crate::scenes::machine::single(8 * k, seed)),
        Kind::Fleet => Box::new(crate::scenes::fleet::fleet(k, seed)),
        Kind::Pickups => Box::new(crate::scenes::pickups::scene(k, seed)),
        Kind::Harness => Box::new(crate::scenes::harness::scene(k, seed)),
        Kind::Grid => Box::new(crate::scenes::grid::scene(k, seed)),
        Kind::Hydraulics => Box::new(crate::scenes::hydraulics::scene(k, seed)),
        Kind::Everything => Box::new(crate::scenes::fleet::everything(k, seed)),
        Kind::Collapse => Box::new(crate::scenes::collapse::scene(k, seed)),
        Kind::Pile => Box::new(crate::scenes::pile::scene(k)),
        Kind::Vehicle => Box::new(crate::scenes::vehicle::scene(k, seed)),
    }
}
