//! Two crush zones struck together (`damage-wear-impacts.md` §2.1 step 2): a follower's front zone into a leader's
//! rear zone along a lane, as in a pile-up. The two fold in series, so the pair carries the weaker zone's force and
//! that zone folds first; once it bottoms out, the other folds at its own force; once both have, the row is rigid.
//!
//! Each step, before the world steps, [`Pair::prepare`] sets one crush row on the two bodies, its rate the tips'
//! separation along the lane: touching once the tips, less what both have folded, meet; capped at the weaker force at
//! the closing speed; its stroke what both have left. After the step, [`Pair::account`] adds the row's work, its
//! impulse times the mean of the closing speeds before and after, to the crush while stroke was left and the rest to
//! the stop, and gives the depth folded over the step, that work over the force, to the zone that folded (as
//! [`crate::zone`] has it).

use kn_math::DVec3;
use kn_physics::{ExternalKind, ExternalRowId, JointError, RowSide, World};

use crate::zone::Zone;

/// A follower's front zone and a leader's rear zone on one lane.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pair {
    /// The follower's front zone.
    pub front: Zone,
    /// The leader's rear zone.
    pub rear: Zone,
    /// The lane, from the follower towards the leader, world, unit.
    pub lane: DVec3,
    /// The work the tubes have taken, J.
    pub crush_work: f64,
    /// The work the rigid stop has taken, J.
    pub stop_work: f64,
    row: Option<ExternalRowId>,
    /// The closing speed before the step, m/s.
    before: f64,
    /// The stroke left when the step began, m.
    left: f64,
    /// The tubes' force over the step, N, and the share of the step they give it for.
    cap: f64,
    /// See `cap`.
    share: f64,
    /// How far the tips have been pressed past where they met, as their bodies' places have it, m.
    pressed: f64,
    /// Which zone folds this step: the front (true) or the rear.
    front_folds: bool,
}

/// A zone's tip and its velocity, world.
fn tip(world: &World, zone: &Zone) -> Option<(DVec3, DVec3)> {
    let pose = world.pose(zone.body)?;
    let (v, w) = world.velocity(zone.body)?;
    let arm = pose.rotation * zone.tip;
    Some((pose.position + arm, v + w.cross(arm)))
}

impl Pair {
    /// The follower's `front` zone and the leader's `rear` along `lane`.
    #[must_use]
    pub fn new(front: Zone, rear: Zone, lane: DVec3) -> Self {
        Self {
            front,
            rear,
            lane: lane.normalize_or_zero(),
            crush_work: 0.0,
            stop_work: 0.0,
            row: None,
            before: 0.0,
            left: 0.0,
            cap: 0.0,
            share: 1.0,
            pressed: 0.0,
            front_folds: true,
        }
    }

    /// Sets the pair's row for the next step, adding it the first time.
    ///
    /// # Errors
    ///
    /// As [`World::add_external_row`]'s, for a body not in `world`.
    pub fn prepare(&mut self, world: &mut World) -> Result<(), JointError> {
        let ((a, va), (b, vb)) = tip(world, &self.front).zip(tip(world, &self.rear)).ok_or(JointError::NoSuchBody)?;
        let apart = (b - a).dot(self.lane);
        let force = self.row.and_then(|r| world.external_row_force(r)).unwrap_or(0.0);
        if apart > -self.pressed && force == 0.0 {
            self.pressed = self.front.crushed + self.rear.crushed;
        }
        self.pressed = self.pressed.max(-apart);
        let closing = (va - vb).dot(self.lane);
        let (left_f, left_r) =
            ((self.front.stroke() - self.front.crushed).max(0.0), (self.rear.stroke() - self.rear.crushed).max(0.0));
        let run = closing * world.settings().step.value();
        let (force_f, force_r) = (self.front.force(closing, run), self.rear.force(closing, run));
        self.front_folds = left_r <= 0.0 || (left_f > 0.0 && force_f <= force_r);
        self.cap = if self.front_folds { force_f } else { force_r };
        self.left = left_f + left_r;
        self.before = closing;
        // In the step they meet in, the tubes push only from when they touch.
        let (gap, run) = (apart + self.pressed, closing * world.settings().step.value());
        self.share = if gap > 0.0 && gap < run { 1.0 - gap / run } else { 1.0 };
        let kind = ExternalKind::Crush { gap, cap: self.cap * self.share, stroke: self.left };
        let sides = [
            RowSide::Body { body: self.front.body, force: -self.lane, point: a, moment: DVec3::ZERO },
            RowSide::Body { body: self.rear.body, force: self.lane, point: b, moment: DVec3::ZERO },
        ];
        match self.row {
            Some(row) => {
                world.set_external_row_sides(row, &sides);
                world.set_external_row(row, kind);
            }
            None => self.row = Some(world.add_external_row(&sides, kind)?),
        }
        Ok(())
    }

    /// Adds the step's work and folds the zone that folded, after the world has stepped.
    pub fn account(&mut self, world: &World) {
        let (Some(row), Some(((_, va), (_, vb)))) = (self.row, tip(world, &self.front).zip(tip(world, &self.rear)))
        else {
            return;
        };
        let force = world.external_row_force(row).unwrap_or(0.0).max(0.0);
        let after = (va - vb).dot(self.lane);
        let travel = 0.5 * (self.before + after) * world.settings().step.value();
        let work = force * travel;
        let folded = ((self.cap * self.share).min(force) * travel.clamp(0.0, self.left)).min(work.max(0.0));
        self.crush_work += folded;
        self.stop_work += work - folded;
        if self.cap > 0.0 {
            let depth = folded / self.cap;
            let zone = if self.front_folds { &mut self.front } else { &mut self.rear };
            let room = (zone.stroke() - zone.crushed).max(0.0);
            zone.crushed += depth.min(room);
            let rest = depth - depth.min(room);
            let other = if self.front_folds { &mut self.rear } else { &mut self.front };
            other.crushed += rest.min((other.stroke() - other.crushed).max(0.0));
        }
    }
}

#[cfg(test)]
mod tests;
