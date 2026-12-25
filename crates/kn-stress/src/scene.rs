//! The monster scenes (plan, section 17.2), their budgets (section 17.3) and how one is built by name.

use crate::Stage;
use crate::hash::Hasher;
use crate::readings::Readings;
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
    /// J: a town of 8,300 cables on one AC system (plan, section 17.1a), in the ×100 tier alone.
    Town,
}

/// The owner's bar (plan, section 17.1a), ms: the simulation's average frame at the ×100 sizes, and the most any frame
/// may take, a switch's, a fault's or a breakage's included.
pub const HUNDRED: (f64, f64) = (8.0, 16.7);

impl Kind {
    /// The gate's scenes, in the plan's order.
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

    /// The ×100 tier (plan, section 17.1a): 100 times the first game's biggest circuits and vehicles, each a scene and the
    /// scale that is that size. C at 2, as the plan names it, is 21,000 nodes but 4,500 power cables; at 6 it has the
    /// 12,800 of the plan's row. J is 8,300 cables on one AC system, E at 16 has 8,000 lengths of hose, and I the 100,000 parts.
    pub const HUNDREDFOLD: [(Self, u32); 5] =
        [(Self::Harness, 2), (Self::Harness, 6), (Self::Town, 1), (Self::Hydraulics, 16), (Self::Vehicle, 1)];

    /// Whether it is, at `scale`, one of the ×100 tier's.
    #[must_use]
    pub fn is_hundredfold(self, scale: u32) -> bool {
        Self::HUNDREDFOLD.contains(&(self, scale))
    }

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
            Self::Town => "J-town",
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
        Self::ALL.into_iter().chain([Self::Town]).find(|k| {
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
            // Plan 17.3 and decisions §65: re-set from the 60 Hz era's 6 ms to 0.85 of its best quiet measurement (12.6-14.2
            // ms), reachable but under pressure, as A's was (§39); the 33 ms cap on every frame unchanged.
            Self::Collapse => Budget { worst: None, hitch: Some(33.0), every_frame: true, ..frame(12.0, 0.0) },
            Self::Pile => Budget { per: Per::WorldStep, ..frame(4.0, 8.0) },
            // Section 17.1a: 8 ms a frame for the 100x size, no frame over 16.7 ms on an edit or a part breaking off.
            Self::Vehicle | Self::Town => {
                Budget { hitch: Some(HUNDRED.1), every_frame: true, ..frame(HUNDRED.0, HUNDRED.1) }
            }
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

/// A scene's runtime counters across all of its islands.
#[derive(Clone, Copy, Debug, Default)]
pub struct Metrics {
    /// Network nodes and elements.
    pub network_size: [usize; 2],
    /// Physics faults, failed solves, unconverged solves, unsettled contacts.
    pub faults: [u64; 4],
    /// Widest loop joint gap seen so far, m.
    pub loop_gap: f64,
    /// Short-stepped solves, singular parts, refused world inputs.
    pub folds: [u64; 3],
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
    /// Whether this scene benefits from stepping whole frames as parallel island tasks.
    fn is_parallel_frame(&self) -> bool {
        self.stages().len() > 1
    }
    /// Its world and networks (one per independent `Stage` island).
    fn stages(&self) -> Vec<&Stage>;
    /// Its worlds and networks, to change (a gate's reference settings).
    fn stages_mut(&mut self) -> Vec<&mut Stage>;
    /// Cuts each of its steps from the next on in `times`, its controls as often as before (the gate's row R4).
    fn make_finer(&mut self, times: u32) {
        self.stages_mut().into_iter().for_each(|s| s.make_finer(times));
    }
    /// What it reads now ([`Readings`]).
    fn readings(&self) -> Readings {
        let mut out = Readings::default();
        self.stages().into_iter().for_each(|s| out.stage(s));
        out
    }
    /// Its worlds', solvers' and networks' saves, in order (plan 1.06, `save.rs`).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    fn save(&self) -> Result<Vec<Vec<u8>>, String> {
        let mut out = Vec::new();
        for stage in self.stages() {
            crate::save::save_stage(stage, &mut out)?;
        }
        Ok(out)
    }
    /// Reads [`Scene::save`]'s saves back into a scene built the same way.
    ///
    /// # Errors
    ///
    /// Saves that are not this scene's.
    fn load(&mut self, saves: &[Vec<u8>]) -> Result<(), String> {
        let mut reader = saves.iter();
        for stage in self.stages_mut() {
            crate::save::load_stage(stage, &mut reader)?;
        }
        if reader.next().is_some() { Err("too many saves".to_owned()) } else { Ok(()) }
    }
    /// Its size.
    fn info(&self) -> Info;
    /// Runtime metrics aggregated across every island.
    fn metrics(&self) -> Metrics {
        let mut m = Metrics::default();
        for stage in self.stages() {
            let (n, e) = stage.network_size();
            m.network_size[0] += n;
            m.network_size[1] += e;
            let (f, u) = stage.solve_faults();
            m.faults[0] += stage.world.faults();
            m.faults[1] += u64::from(f);
            m.faults[2] += u64::from(u);
            m.faults[3] += stage.world.unsettled();
            let gap = stage.world.worst_loop_gap().map_or(0.0, |(_, g)| g.value());
            m.loop_gap = kn_math::det::max(m.loop_gap, gap);
            let (s, g) = stage.short_steps();
            m.folds[0] += u64::from(s);
            m.folds[1] += u64::from(g);
            m.folds[2] += stage.world.refused();
        }
        m
    }
    /// Visual bodies across all islands: `(island, body_index, shape, material, pose)`.
    fn visuals(&self) -> Vec<(usize, usize, kn_physics::Shape, kn_physics::Material, kn_physics::Pose)> {
        let mut out = Vec::new();
        for (island, stage) in self.stages().iter().enumerate() {
            let w = &stage.world;
            for (idx, b) in w.bodies().enumerate() {
                if let (Some(shape), Some(material), Some(pose)) = (w.shape(b), w.material(b), w.pose(b)) {
                    if island > 0 && shape.volume().value() >= 1e6 {
                        continue;
                    }
                    out.push((island, idx, shape, material, pose));
                }
            }
        }
        out
    }
    /// The lines its ropes lie on, for drawing them.
    fn ropes(&self) -> Vec<Vec<kn_math::DVec3>> {
        let each = |stage: &Stage| stage.world.ropes().map(|r| stage.world.rope_curve(r)).collect::<Vec<_>>();
        self.stages().into_iter().flat_map(each).collect()
    }
    /// Current pose of `(island, body_index)` for visual syncing.
    fn body_pose(&self, island: usize, body: usize) -> Option<kn_physics::Pose> {
        let stages = self.stages();
        let w = &stages.get(island)?.world;
        let id = w.bodies().nth(body)?;
        w.pose(id)
    }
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
        Kind::Machine => Box::new(crate::implicit::scene::single(k, seed)),
        Kind::Monster => Box::new(crate::implicit::scene::single(8 * k, seed)),
        Kind::Fleet => Box::new(crate::scenes::fleet::fleet(k, seed)),
        Kind::Pickups => Box::new(crate::scenes::pickups::scene(k, seed)),
        Kind::Harness => Box::new(crate::scenes::harness::scene(k, seed)),
        Kind::Grid => Box::new(crate::scenes::grid::scene(k, seed)),
        Kind::Hydraulics => Box::new(crate::scenes::hydraulics::scene(k, seed)),
        Kind::Everything => Box::new(crate::scenes::fleet::everything(k, seed)),
        Kind::Collapse => Box::new(crate::scenes::collapse::scene(k, seed)),
        Kind::Pile => Box::new(crate::scenes::pile::scene(k)),
        Kind::Vehicle => Box::new(crate::scenes::vehicle::scene(k, seed)),
        Kind::Town => Box::new(crate::scenes::town::scene(k, seed)),
    }
}

/// What a scene's parts say, said once by those that say the same, and only the first few kinds of it: a hundred cranes at one work are one line.
pub(crate) fn told(parts: &[String]) -> String {
    const KINDS: usize = 6;
    let mut kinds: Vec<(&String, u32)> = Vec::new();
    for part in parts {
        match kinds.iter_mut().find(|k| k.0 == part) {
            Some(k) => k.1 += 1,
            None => kinds.push((part, 1)),
        }
    }
    let mut out: Vec<String> =
        kinds.iter().take(KINDS).map(|(s, n)| if *n > 1 { format!("{n} × {s}") } else { (*s).clone() }).collect();
    let more: u32 = kinds.iter().skip(KINDS).map(|k| k.1).sum();
    if more > 0 {
        out.push(format!("and {more} more"));
    }
    out.join("; ")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A hundred cranes that stand alike are one line, and of many that differ the first six and a count.
    #[test]
    fn parts_that_say_the_same_say_it_once() {
        let cranes = vec!["hook at 3.8 m".to_owned(); 100];
        assert_eq!(told(&[cranes, vec!["2 fuses blown".to_owned()]].concat()), "100 × hook at 3.8 m; 2 fuses blown");
        let all: Vec<String> = (0..9).map(|k| k.to_string()).collect();
        assert_eq!(told(&all), "0; 1; 2; 3; 4; 5; and 3 more");
    }
}
