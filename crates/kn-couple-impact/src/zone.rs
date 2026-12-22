//! A crush zone against a rigid barrier (`damage-wear-impacts.md` §2.1 step 2, §3.1).
//!
//! The zone is a tip on its body and a list of stages, each a thin-walled tube of a length (a crash box, the rail
//! behind it). Each step, before the world steps, [`Zone::prepare`] sets its crush row: touching when the tip, less
//! what is already folded, reaches the barrier; capped at the stage's mean crush force at the tip's closing speed
//! (Abramowicz and Jones with Cowper and Symonds, `kn-impact`); with the stroke still left in all the stages. After the
//! step, [`Zone::account`] adds the row's work, its impulse times the mean of the tip's closing speeds before and
//! after (exact for one row, §2.1, and so counting a rigid stop's loss within one step too): the cap times the travel
//! within the stroke that was left to the crush work, the rest to the stop's.
//!
//! The folded depth is that travel under the cap, so the cap times the depth is the crush work at any step: a body's place
//! goes by its speed at each step's end, which left a car stopped from 10 km/h half a step's travel, 4 of 36 mm, short at
//! 240 Hz (IMP-08). The row reads the tip where the body has it, and once it leaves the barrier it is as short as it is
//! folded. The barrier is a plane, so the zone strikes it
//! square; an oblique strike, and a crush between two bodies, wait for the contact's own crush cap.

use kn_impact::{RateLaw, Tube};
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_units::{Meters, MetersPerSecond, Pascals};

/// A rigid barrier: a plane through `point`, its `normal` pointing out of it, towards what strikes it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Barrier {
    /// A point on its face, world.
    pub point: DVec3,
    /// Its outward normal, world, unit.
    pub normal: DVec3,
}

/// One stage of a crush zone: a tube of a length and flow stress.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stage {
    /// The tube.
    pub tube: Tube,
    /// Its length.
    pub length: Meters,
    /// Its flow stress, `½ (f_y + f_u)`.
    pub flow: Pascals,
}

impl Stage {
    /// The stroke it folds before it is solid (`kn-impact`'s `0.73 L` or `0.75 L`).
    #[must_use]
    pub fn stroke(&self) -> f64 {
        self.tube.stroke(self.length).value()
    }
}

/// A crush zone on a body.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Zone {
    /// The body.
    pub body: BodyId,
    /// Its tip, in the body's own frame.
    pub tip: DVec3,
    /// Its stages, from the tip back.
    pub stages: Vec<Stage>,
    /// The tubes' rate law.
    pub rate: RateLaw,
    /// The depth folded so far, m.
    pub crushed: f64,
    /// How far its tip has been pressed past where it began, as its body's place has it, m.
    pressed: f64,
    /// The work the tubes have taken, J.
    pub crush_work: f64,
    /// The work the stop has taken once the tubes bottomed out, J.
    pub stop_work: f64,
    /// Its row.
    row: Option<ExternalRowId>,
    /// The tip's closing speed before the step, m/s.
    before: f64,
    /// The stroke left when the step began, m.
    left: f64,
    /// The tubes' force over the step, N, and the share of the step they give it for.
    cap: f64,
    /// See `cap`.
    share: f64,
}

impl Zone {
    /// A zone of `stages` at `tip` on `body`, nothing folded yet.
    #[must_use]
    pub fn new(body: BodyId, tip: DVec3, stages: Vec<Stage>, rate: RateLaw) -> Self {
        Self {
            body,
            tip,
            stages,
            rate,
            crushed: 0.0,
            pressed: 0.0,
            crush_work: 0.0,
            stop_work: 0.0,
            row: None,
            before: 0.0,
            left: 0.0,
            cap: 0.0,
            share: 1.0,
        }
    }

    /// The stroke all its stages fold, m.
    #[must_use]
    pub fn stroke(&self) -> f64 {
        self.stages.iter().map(Stage::stroke).sum()
    }

    /// The tip's place and its velocity, world; `None` for a body not in `world`.
    fn tip_motion(&self, world: &World) -> Option<(DVec3, DVec3)> {
        let pose = world.pose(self.body)?;
        let (v, w) = world.velocity(self.body)?;
        let arm = pose.rotation * self.tip;
        Some((pose.position + arm, v + w.cross(arm)))
    }

    /// The crushing force at the depth folded and closing speed `speed`: the stage the depth is in, at its mean
    /// force strengthened by the rate; 0 once all are folded.
    #[must_use]
    pub fn force(&self, speed: f64) -> f64 {
        let mut start = 0.0;
        for stage in &self.stages {
            let end = start + stage.stroke();
            if self.crushed < end {
                let s = MetersPerSecond::new(speed.max(0.0));
                return stage.tube.dynamic_force(stage.flow, s, self.rate).value();
            }
            start = end;
        }
        0.0
    }

    /// Sets its crush row for the next step against `barrier`, adding it the first time.
    ///
    /// # Errors
    ///
    /// As [`World::add_external_row`]'s, for a body not in `world`.
    pub fn prepare(&mut self, world: &mut World, barrier: &Barrier) -> Result<(), JointError> {
        let (tip, velocity) = self.tip_motion(world).ok_or(JointError::NoSuchBody)?;
        let height = (tip - barrier.point).dot(barrier.normal);
        if height > -self.pressed && self.last_force(world) == 0.0 {
            self.pressed = self.crushed;
        }
        self.pressed = self.pressed.max(-height);
        self.crushed = self.crushed.max(self.pressed);
        let left = (self.stroke() - self.crushed).max(0.0);
        let closing = -velocity.dot(barrier.normal);
        self.before = closing;
        (self.left, self.cap) = (left, self.force(closing));
        // In the step it arrives in, the tubes push only from when it touches.
        let (gap, run) = (height + self.pressed, closing * world.settings().step.value());
        self.share = if gap > 0.0 && gap < run { 1.0 - gap / run } else { 1.0 };
        let kind = ExternalKind::Crush { gap, cap: self.cap * self.share, stroke: left };
        match self.row {
            Some(row) => {
                let side = RowSide::Body { body: self.body, force: barrier.normal, point: tip, moment: DVec3::ZERO };
                world.set_external_row_sides(row, &[side]);
                world.set_external_row(row, kind);
            }
            None => {
                let side = RowSide::Body { body: self.body, force: barrier.normal, point: tip, moment: DVec3::ZERO };
                self.row = Some(world.add_external_row(&[side], kind)?);
            }
        }
        Ok(())
    }

    /// Adds the step's work against `barrier`, after the world has stepped.
    pub fn account(&mut self, world: &World, barrier: &Barrier) {
        let (Some(row), Some((_, velocity))) = (self.row, self.tip_motion(world)) else {
            return;
        };
        let force = world.external_row_force(row).unwrap_or(0.0).max(0.0);
        let after = -velocity.dot(barrier.normal);
        let travel = 0.5 * (self.before + after) * world.settings().step.value();
        // The tubes fold at their cap for the stroke that was left; what the row took beyond it, the stop took.
        let work = force * travel;
        let folded = ((self.cap * self.share).min(force) * travel.clamp(0.0, self.left)).min(work.max(0.0));
        self.crush_work += folded;
        if self.cap > 0.0 {
            self.crushed = (self.crushed + folded / self.cap).min(self.stroke());
        }
        self.stop_work += work - folded;
    }

    /// The force its row carried over the last step, N.
    #[must_use]
    pub fn last_force(&self, world: &World) -> f64 {
        self.row.and_then(|r| world.external_row_force(r)).unwrap_or(0.0)
    }
}

#[cfg(test)]
mod tests;
