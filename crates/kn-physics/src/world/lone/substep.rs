//! The packed solver's state and its part of each substep, run colour by colour on the thread pool.

use rayon::prelude::*;

use super::constraint::Constraint;
use super::stages::{Blocks, Context, Stage};
use super::state::{BodyMass, BodyState};
use crate::pose::Pose;
use crate::world::World;
use crate::world::rows::{CONTACT_DAMPING, CONTACT_HERTZ};
use crate::world::solve::Soft;

/// Constraints per task.
const CHUNK: usize = 64;
/// Bodies per task when reading and writing them.
const BODY_CHUNK: usize = 256;
/// Position-level passes over the pushing points, as the general solver's contacts get (`world/project.rs`).
const PASSES: usize = 3;

/// The packed solver for lone bodies (single free bodies: most of a pile of boxes).
#[derive(Debug, Default)]
pub(crate) struct Lone {
    /// Each tree's packed body, or [`STILL`] if it is not an awake lone body.
    pub(crate) index: Vec<u32>,
    /// Each packed body's tree.
    pub(crate) trees: Vec<usize>,
    pub(crate) mass: Vec<BodyMass>,
    pub(crate) state: Vec<BodyState>,
    /// The touching pairs left to the general solver, by index in the contact set.
    pub(crate) general: Vec<usize>,
    /// The constraints, grouped by colour.
    pub(crate) constraints: Vec<Constraint>,
    /// Each colour's range in `constraints`.
    pub(crate) colours: Vec<(usize, usize)>,
    /// Whether the last colour is the overflow, solved in order on one thread.
    pub(crate) overflow: bool,
    /// Packed bodies the general solver's rows also touch: their state is handed across around its passes.
    pub(crate) shared: Vec<usize>,
    /// The awake trees the general solver integrates (every awake tree that is not packed).
    pub(crate) general_trees: Vec<usize>,
}

impl Clone for Lone {
    /// The packed solver holds only one step's working state, rebuilt at every step's start.
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl Lone {
    fn body(&self, i: usize) -> Option<(&BodyState, &BodyMass, usize)> {
        Some((self.state.get(i)?, self.mass.get(i)?, *self.trees.get(i)?))
    }
}

impl World {
    /// Reads the lone bodies from their trees at the step's start, and the constraints' kept impulses.
    pub(crate) fn lone_gather(&mut self) {
        let lone = &mut self.lone;
        let trees = &self.trees;
        lone.mass = lone
            .trees
            .par_iter()
            .with_min_len(BODY_CHUNK)
            .map(|&t| trees.get(t).map_or(still_mass(Pose::IDENTITY), BodyMass::of))
            .collect();
        lone.state = lone
            .trees
            .par_iter()
            .with_min_len(BODY_CHUNK)
            .map(|&t| trees.get(t).map_or_else(BodyState::default, BodyState::of))
            .collect();
        let points = self.contacts.points();
        lone.constraints.par_chunks_mut(CHUNK).for_each(|chunk| chunk.iter_mut().for_each(|c| c.load_impulses(points)));
    }

    /// Integrates the lone bodies' free motion over the substep, and gives the shared bodies' trees what the
    /// general solver reads.
    pub(crate) fn lone_free(&mut self, h: f64) {
        let g = self.settings.gravity;
        let lone = &mut self.lone;
        lone.mass.par_iter_mut().zip(&lone.state).with_min_len(BODY_CHUNK).for_each(|(m, s)| m.integrate(s, g, h));
        for &i in &self.lone.shared {
            let Some((s, m, t)) = self.lone.body(i) else { continue };
            if let Some(t) = self.trees.get_mut(t) {
                s.hand_out_start(m, t);
            }
        }
    }

    /// Hands the shared bodies' velocities (`velocity`) or poses to the general solver's trees.
    pub(crate) fn lone_hand_out(&mut self, velocity: bool) {
        for &i in &self.lone.shared {
            let Some((s, m, t)) = self.lone.body(i) else { continue };
            if let Some(t) = self.trees.get_mut(t) {
                if velocity {
                    s.write_velocity(t);
                } else {
                    s.write_pose(m, t);
                }
            }
        }
    }

    /// Takes the shared bodies' velocities or poses back from the general solver's trees.
    pub(crate) fn lone_take_back(&mut self, velocity: bool) {
        for &i in &self.lone.shared {
            let Some((s, m, t)) = self.lone.body(i) else { continue };
            if let Some(t) = self.trees.get(t) {
                if velocity {
                    s.read_velocity(t);
                } else {
                    s.read_pose(m, t);
                }
            }
        }
    }

    /// Runs a sequence of the packed solver's stages on the thread pool.
    fn lone_run(&mut self, stages: &[Stage]) {
        let h = self.substep();
        let soft = Soft::new(kn_math::det::min(CONTACT_HERTZ, 0.25 / h), CONTACT_DAMPING, h);
        let lone = &mut self.lone;
        let cx = Context { state: &lone.state, mass: &lone.mass, points: self.contacts.points(), h, soft };
        Blocks::new(&mut lone.constraints, &lone.colours, lone.overflow).run(stages, &cx);
    }

    fn colours(&self) -> core::ops::Range<usize> {
        0..self.lone.colours.len()
    }

    /// The constraints' anchors and masses for the substep, then the warm start.
    pub(crate) fn lone_begin(&mut self) {
        let stages: Vec<Stage> = [Stage::Refresh].into_iter().chain(self.colours().map(Stage::Warm)).collect();
        self.lone_run(&stages);
    }

    /// The biased pass, then the bodies' positions.
    pub(crate) fn lone_push(&mut self) {
        let stages: Vec<Stage> = self.colours().map(|c| Stage::Solve(c, true)).chain([Stage::Integrate]).collect();
        self.lone_run(&stages);
    }

    /// The position passes (the first sets each pushing point's target from its velocity, which these passes do
    /// not change), then the relaxing pass.
    pub(crate) fn lone_settle(&mut self) {
        let mut stages: Vec<Stage> =
            (0..PASSES).flat_map(|pass| self.colours().map(move |c| Stage::Project(c, pass))).collect();
        stages.extend(self.colours().map(|c| Stage::Solve(c, false)));
        self.lone_run(&stages);
    }

    /// Writes every lone body's state into its tree at the step's end; a body that could not be integrated is put
    /// to sleep.
    pub(crate) fn lone_finish(&mut self) {
        let lone = &self.lone;
        self.trees.par_iter_mut().enumerate().with_min_len(BODY_CHUNK).for_each(|(ti, t)| {
            let Some(i) = lone.index.get(ti).and_then(|&i| usize::try_from(i).ok()) else { return };
            let Some((s, m, _)) = lone.body(i) else { return };
            s.finish(m, t);
            if m.frozen {
                crate::world::step::sleep(t);
            }
        });
    }

    /// Keeps the constraints' impulses with the contact points for the next step.
    pub(crate) fn lone_store(&mut self) {
        let points = self.contacts.points_mut();
        for c in &self.lone.constraints {
            c.store_impulses(points);
        }
    }
}

/// A body that does not move, at `start`.
fn still_mass(start: Pose) -> BodyMass {
    BodyMass {
        mass: 0.0,
        inertia: kn_math::DVec3::ZERO,
        force: kn_math::DVec3::ZERO,
        torque: kn_math::DVec3::ZERO,
        frozen: true,
        inv_mass: 0.0,
        inv_inertia: kn_math::DMat3::ZERO,
        start,
        dx: kn_math::DVec3::ZERO,
        dth: kn_math::DVec3::ZERO,
        v_free: kn_math::DVec3::ZERO,
        w_free: kn_math::DVec3::ZERO,
    }
}
