//! A scene made of parts on one stage: each part (a machine, a harness, a grid, a hydraulic rig, a structure)
//! moves its own controls before every step, and the stage steps the world and every network together. Scene F is
//! every other scene's parts on one stage.

use crate::Stage;
use crate::scene::{Info, Scene};
use crate::stage::Split;

/// A part of a scene: its controls and its size.
pub trait Part: Send + Sync {
    /// Moves its controls for the step about to run at time `t` (s), the `step`-th; returns whether it changed a
    /// network's topology (a switch, fuse, relay, breaker or fault).
    fn control(&mut self, stage: &mut Stage, t: f64, step: u64) -> bool;
    /// Whether it takes its controls at every step, however short ([`Stage::make_finer`]): one that pushes on its bodies does.
    fn each_step(&self) -> bool {
        false
    }
    /// Its bodies, joints, loop joints and couplings.
    fn counts(&self) -> (usize, usize, usize, usize);
    /// What has happened in it.
    fn status(&self, stage: &Stage) -> String {
        let _ = stage;
        String::new()
    }
}

/// A scene of parts.
pub struct Composite {
    stage: Stage,
    parts: Vec<Box<dyn Part>>,
    steps: u64,
    steps_per_frame: u32,
}

impl Composite {
    /// A scene of `parts` on `stage`, `steps_per_frame` world steps to a 60 fps frame.
    #[must_use]
    pub fn new(stage: Stage, parts: Vec<Box<dyn Part>>, steps_per_frame: u32) -> Self {
        Self { stage, parts, steps: 0, steps_per_frame }
    }
    /// Its stage.
    #[must_use]
    pub fn stage(&self) -> &Stage {
        &self.stage
    }

    /// Its stage, mutable.
    pub fn stage_mut(&mut self) -> &mut Stage {
        &mut self.stage
    }
}

impl Scene for Composite {
    fn step(&mut self) -> Split {
        let t = crate::time_of(self.steps, self.stage.dt);
        let mut event = false;
        let started = std::time::Instant::now();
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

    fn stages(&self) -> Vec<&Stage> {
        vec![&self.stage]
    }

    fn stages_mut(&mut self) -> Vec<&mut Stage> {
        vec![&mut self.stage]
    }

    fn info(&self) -> Info {
        let (bodies, joints, loops, couplings) = self
            .parts
            .iter()
            .map(|p| p.counts())
            .fold((0, 0, 0, 0), |a, b| (a.0 + b.0, a.1 + b.1, a.2 + b.2, a.3 + b.3));
        let (nodes, elements) = self.stage.network_size();
        let networks = self.stage.nets.len() + self.stage.ac.len();
        let (parts, real) = self.stage.world.moving_parts();
        Info {
            bodies,
            joints,
            loops,
            moving: [parts, real],
            couplings,
            nodes,
            elements,
            networks,
            steps_per_frame: self.steps_per_frame,
        }
    }

    fn status(&self) -> String {
        let parts: Vec<String> = self.parts.iter().map(|p| p.status(&self.stage)).filter(|s| !s.is_empty()).collect();
        let (fails, unconverged) = self.stage.solve_faults();
        let mut out = crate::scene::told(&parts);
        if fails + unconverged > 0 {
            out.push_str(&format!(" [solves failed {fails}, unconverged {unconverged}]"));
        }
        out
    }
}
