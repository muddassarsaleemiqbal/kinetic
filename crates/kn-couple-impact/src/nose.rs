//! A car's front against a post (`damage-wear.md` §8.2, bench 2; `damage-wear-impacts.md` §3.1): two rails, each a crash box and the rail behind
//! it, and a bumper across their ends. Against a wall both rails fold together; a post meets the bumper at one place, `s` off the car's
//! middle, and what gives is whatever is weakest there:
//!
//! - **The bumper bends in** between the rails' ends, `a` either side, on four plastic hinges, two of them under the post: `F = 4 a M / (a² − s²)`
//!   (limit analysis; Jones, *Structural Impact*, 2nd ed. 2012, ch. 2). It lets the post in as far as the engine, which does not give.
//! - **The nearer rail folds** once it bears its force: by the bumper as a lever on both rails, `F = 2 a P / (a + |s|)`. In the middle that is both
//!   rails' force, before one rail only that one's.
//! - **Outside the rails** the bumper's end folds back, `F = M / (|s| − a)`, a fraction of what the rails bear, and nothing else holds until the
//!   post reaches the front wheel: the small overlap that crash tests found cars so weak in.
//!
//! The push is along the car, at the post's place, so off the middle it turns the car round the post. The dent holds the post sideways,
//! first by friction and then by its walls; how soon is an **estimate**.
//!
//! Each step it sets a crush row and counts its work as [`crate::zone`] does.

use kn_impact::RateLaw;
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};

use crate::zone::{Stage, row_of};

/// The friction of a bumper on a post, and how far in, over the post's radius, the dent's walls hold it as well as its bottom does.
const RUBS: f64 = 0.3;
const HELD: f64 = 2.0;
/// The gap of a row that touches nothing, m.
const AWAY: f64 = 1e3;

/// An upright post that does not give: its axis goes through `at`, world.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Post {
    /// A point on its axis.
    pub at: DVec3,
    /// Its radius, m.
    pub radius: f64,
}

/// How a car's front is built. Its body's `x` runs forward, `y` up and `z` across.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Built {
    /// The bumper's middle, in the body's frame, and half its width, m.
    pub tip: DVec3,
    /// See `tip`.
    pub half: f64,
    /// How far off the middle each rail runs, m, and its stages from the bumper back.
    pub apart: f64,
    /// See `apart`.
    pub rail: Vec<Stage>,
    /// The bending moment the bumper gives at, N·m.
    pub bumper: f64,
    /// How far behind the bumper the engine stands and half its width, m.
    pub engine: (f64, f64),
    /// How far behind the bumper the front wheels stand, m.
    pub wheel: f64,
}

/// A car's front meeting a post.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Nose {
    /// The body.
    pub body: BodyId,
    /// How it is built.
    pub built: Built,
    rate: RateLaw,
    /// How deep the post has come in, m, and what of that the nearer rail folded; the rest the bumper bent.
    pub crushed: f64,
    /// See `crushed`.
    pub folded: f64,
    /// Where on the front the post came in, m off the middle, once it has.
    pub met: Option<f64>,
    /// The work the front has taken, J, and what the engine or the wheel took dead.
    pub crush_work: f64,
    /// See `crush_work`.
    pub stop_work: f64,
    /// The push's row and the sideways one's.
    rows: Option<[ExternalRowId; 2]>,
    /// How far in the post is as the body's place has it, m.
    pressed: f64,
    /// The closing speed before the step, m/s; what was left when it began, m; the force it gives at, N, and the share of the step it does;
    /// whether the rail is what gives.
    before: f64,
    left: f64,
    cap: f64,
    share: f64,
    folds: bool,
}

impl Nose {
    /// The front of `body`, whole.
    #[must_use]
    pub fn new(body: BodyId, built: Built, rate: RateLaw) -> Self {
        Self {
            body,
            built,
            rate,
            crushed: 0.0,
            folded: 0.0,
            met: None,
            crush_work: 0.0,
            stop_work: 0.0,
            rows: None,
            pressed: 0.0,
            before: 0.0,
            left: 0.0,
            cap: 0.0,
            share: 1.0,
            folds: false,
        }
    }

    /// What it gives at with the post `s` m off its middle, closing at `speed` over the next `run` m: the push, N, and whether it is the rail that gives.
    #[must_use]
    pub fn gives(&self, s: f64, speed: f64, run: f64) -> (f64, bool) {
        let (a, s) = (self.built.apart, s.abs());
        let rail = row_of(&self.built.rail, self.rate, self.folded, (speed, run));
        let bumper = if s < a {
            4.0 * a * self.built.bumper / (a * a - s * s).max(1e-9)
        } else {
            self.built.bumper / (s - a).max(1e-9)
        };
        // Folded to its end, a rail gives no more.
        let rail = if rail > 0.0 { rail * 2.0 * a / (a + s.min(a)) } else { f64::INFINITY };
        (bumper.min(rail), rail < bumper)
    }

    /// How deep the post can come in `s` m off the middle, m.
    #[must_use]
    pub fn room(&self, s: f64) -> f64 {
        let b = &self.built;
        let rail: f64 = b.rail.iter().map(Stage::stroke).sum();
        if s.abs() < b.engine.1 {
            b.engine.0
        } else if s.abs() < b.apart {
            rail
        } else {
            // The wheel stands behind the bumper's end; a post that also meets the rail has the rail to fold.
            b.wheel.min(rail)
        }
    }

    /// Sets its rows for the next step against `post`, adding them the first time.
    ///
    /// # Errors
    ///
    /// As [`World::add_external_row`]'s, for a body not in `world`.
    pub fn prepare(&mut self, world: &mut World, post: &Post) -> Result<(), JointError> {
        let (pose, (v, w)) = world.pose(self.body).zip(world.velocity(self.body)).ok_or(JointError::NoSuchBody)?;
        let local = pose.rotation.inverse() * (post.at - pose.position);
        let (s, tip) = (local.z, self.built.tip);
        let height = local.x - post.radius - tip.x;
        let force = self.last_force(world);
        if height > -self.pressed && force == 0.0 {
            self.pressed = self.crushed;
        }
        let touches = s.abs() < self.built.half;
        if touches {
            self.pressed = self.pressed.max(-height);
            self.crushed = self.crushed.max(self.pressed);
        }
        let point = pose.position + pose.rotation * DVec3::new(tip.x - self.crushed, tip.y, s);
        let ahead = pose.rotation * DVec3::X;
        let closing = (v + w.cross(point - pose.position)).dot(ahead);
        let run = closing * world.settings().step.value();
        let gap = if touches { height + self.pressed } else { AWAY };
        (self.cap, self.folds) = self.gives(s, closing, run - gap.max(0.0));
        self.left = (self.room(s) - self.crushed).max(0.0);
        self.before = closing;
        if gap <= 0.0 && self.met.is_none() {
            self.met = Some(s);
        }
        self.share = if gap > 0.0 && gap < run { 1.0 - gap / run } else { 1.0 };
        let sides = [
            RowSide::Body { body: self.body, force: -ahead, point, moment: DVec3::ZERO },
            RowSide::Body { body: self.body, force: pose.rotation * DVec3::Z, point, moment: DVec3::ZERO },
        ];
        let holds = RUBS + (1.0 - RUBS) * (self.crushed / (HELD * post.radius)).min(1.0);
        let kinds = [
            ExternalKind::Crush { gap, cap: self.cap * self.share, stroke: self.left },
            ExternalKind::Bounded { cap: holds * force, slope: 0.0, rate: 0.0 },
        ];
        if let Some(rows) = self.rows {
            for ((row, side), kind) in rows.into_iter().zip(sides).zip(kinds) {
                world.set_external_row_sides(row, &[side]);
                world.set_external_row(row, kind);
            }
        } else {
            let [push, aside] = sides;
            let [crush, held] = kinds;
            self.rows = Some([world.add_external_row(&[push], crush)?, world.add_external_row(&[aside], held)?]);
        }
        Ok(())
    }

    /// Adds the step's work, after the world has stepped.
    pub fn account(&mut self, world: &World, post: &Post) {
        let (Some(pose), Some((v, w))) = (world.pose(self.body), world.velocity(self.body)) else { return };
        let force = self.last_force(world).max(0.0);
        let local = pose.rotation.inverse() * (post.at - pose.position);
        let arm = pose.rotation * DVec3::new(self.built.tip.x - self.crushed, self.built.tip.y, local.z);
        let after = (v + w.cross(arm)).dot(pose.rotation * DVec3::X);
        let travel = 0.5 * (self.before + after) * world.settings().step.value();
        let work = force * travel;
        let given = ((self.cap * self.share).min(force) * travel.clamp(0.0, self.left)).min(work.max(0.0));
        self.crush_work += given;
        self.stop_work += work - given;
        if self.cap > 0.0 && self.cap.is_finite() {
            let depth = given / self.cap;
            self.crushed += depth;
            self.folded += if self.folds { depth } else { 0.0 };
        }
    }

    /// The push over the last step, N.
    #[must_use]
    pub fn last_force(&self, world: &World) -> f64 {
        self.rows.and_then(|[r, _]| world.external_row_force(r)).unwrap_or(0.0)
    }
}

#[cfg(test)]
mod tests;
