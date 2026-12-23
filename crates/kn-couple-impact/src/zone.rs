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
//! folded.
//!
//! **The first fold** of each tube takes more than the rest to start (§3.1, [`Stage::peak`]): its force begins at `P_max` and falls evenly
//! through that fold to as far under the mean, so that the fold takes the mean's work. A fold is shorter than a car at speed goes in a step, so
//! the row's cap is the mean over the way the step will go.
//!
//! **Struck at an angle** (§3.1, [`Zone::along`]). A zone given its tubes' line meets a barrier `θ` off square with its tip
//! sliding along it, so by the work it does the barrier's push `N` folds the tubes at `N = P / cos θ`, `δ / cos θ` of tube
//! for `δ` of the barrier's normal; and it bends them at each stage's root, `l` behind the tip, by `N l sin θ`. Whichever
//! comes at the lesser push goes first. A tube that bends does not fold again: it turns about its hinge by `φ` with the
//! moment its fold lines still bear ([`Tube::folded_moment`]), `N = M(φ) / (l sin (θ + φ))`, until it lies along the
//! barrier. What the wall rubs off, and what the push takes of the bending section, are left out.

use kn_impact::{RateLaw, Tube};
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_units::{Meters, MetersPerSecond, Pascals, Radians};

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
    /// What starts its first fold, over the mean force it folds at: [`Stage::PLAIN`], [`Stage::BEADED`], or 1 for one that has begun to fold.
    pub peak: f64,
    /// How many such tubes fold side by side.
    pub side_by_side: f64,
}

impl Stage {
    /// The first fold's peak in a plain tube, `P_max / P_m` (Abramowicz and Jones 1984), and in one with beads pressed in it to start it.
    pub const PLAIN: f64 = 1.65;
    /// See [`Stage::PLAIN`].
    pub const BEADED: f64 = 1.15;

    /// One tube of `length` in steel of flow stress `flow`, its first fold at the mean force.
    #[must_use]
    pub const fn new(tube: Tube, length: Meters, flow: Pascals) -> Self {
        Self { tube, length, flow, peak: 1.0, side_by_side: 1.0 }
    }

    /// The work it takes to fold it by `to`, m, over its mean force.
    fn folds(&self, to: f64) -> f64 {
        let first = self.tube.stroke(self.tube.fold() * 2.0).value().min(self.stroke());
        let x = to.min(first);
        to + if first > 0.0 { (self.peak - 1.0) * x * (1.0 - x / first) } else { 0.0 }
    }

    /// Its mean force folded at `speed`, all its tubes', N.
    fn bears(&self, speed: f64, rate: RateLaw) -> f64 {
        self.side_by_side * self.tube.dynamic_force(self.flow, MetersPerSecond::new(speed.max(0.0)), rate).value()
    }

    /// The stroke it folds before it is solid (`kn-impact`'s `0.73 L` or `0.75 L`).
    #[must_use]
    pub fn stroke(&self) -> f64 {
        self.tube.stroke(self.length).value()
    }
}

/// What `stages`, one behind another and folded `crushed` m, bear folded on at `speed`, m/s: the mean over the next `run` m, or what is left
/// of them; each at its mean force strengthened by the rate, its first fold as [`Stage::peak`] has it. Nothing once all are folded.
pub(crate) fn row_of(stages: &[Stage], rate: RateLaw, crushed: f64, (speed, run): (f64, f64)) -> f64 {
    let to = crushed + run.max(1e-6);
    let (mut start, mut work, mut way) = (0.0, 0.0, 0.0);
    for stage in stages {
        let end = start + stage.stroke();
        let (a, b) = (crushed.max(start), to.min(end));
        if b > a {
            work += stage.bears(speed, rate) * (stage.folds(b - start) - stage.folds(a - start));
            way += b - a;
        }
        start = end;
    }
    if way > 0.0 { work / way } else { 0.0 }
}

/// A zone's tubes bent over at a stage's root.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Bend {
    /// The stage it bends at the root of, and the length ahead of it, m.
    stage: usize,
    arm: f64,
    /// Its angle off the barrier's normal as it began, and how far it has turned since, rad.
    from: f64,
    turn: f64,
}

impl Bend {
    /// How far its tip has gone back along the barrier's normal, m.
    fn given(&self) -> f64 {
        self.arm * (libm::cos(self.from) - libm::cos(self.from + self.turn))
    }

    /// How much farther it can, m: until it lies along the barrier.
    fn left(&self) -> f64 {
        (self.arm * libm::cos(self.from + self.turn)).max(0.0)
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
    /// The line they run forward along, in the body's own frame, unit, and their metal's Young's modulus; `None` for a zone
    /// that strikes square whatever its angle.
    line: Option<(DVec3, Pascals)>,
    /// How they have bent.
    bend: Option<Bend>,
    /// The cosine of the angle they stand at off the barrier's normal.
    square: f64,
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
            line: None,
            bend: None,
            square: 1.0,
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

    /// The zone with its tubes running forward along `line`, in the body's frame, so that it meets a barrier at its angle; of
    /// a metal of Young's modulus `modulus`.
    #[must_use]
    pub fn along(self, line: DVec3, modulus: Pascals) -> Self {
        Self { line: Some((line.normalize_or_zero(), modulus)), ..self }
    }

    /// How far its tubes have bent over, or `None` while they stand.
    #[must_use]
    pub fn bent(&self) -> Option<Radians> {
        self.bend.map(|b| Radians::new(b.turn))
    }

    /// Sets the angle it meets `normal` at, and bends it where that takes less than folding it at closing speed `speed` over `run` m.
    fn lean(&mut self, world: &World, normal: DVec3, (speed, run): (f64, f64)) {
        let (Some((line, modulus)), Some(pose)) = (self.line, world.pose(self.body)) else { return };
        if self.bend.is_some() {
            return;
        }
        self.square = (-(pose.rotation * line).dot(normal)).clamp(1e-3, 1.0);
        let from = libm::acos(self.square);
        let (mut push, sine) = (self.force(speed, run) / self.square, libm::sin(from));
        if sine <= 0.0 || push <= 0.0 {
            return;
        }
        let mut arm = -self.crushed;
        for (stage, s) in self.stages.iter().enumerate() {
            arm += s.length.value();
            let bends = s.side_by_side * s.tube.most_moment(s.flow, modulus).value() * self.hastened(s, speed)
                / (arm.max(1e-6) * sine);
            if bends < push {
                push = bends;
                self.bend = Some(Bend { stage, arm, from, turn: 0.0 });
            }
        }
    }

    /// How much more `stage` bears for being folded at `speed`.
    fn hastened(&self, stage: &Stage, speed: f64) -> f64 {
        let s = MetersPerSecond::new(speed.max(0.0));
        stage.tube.dynamic_force(stage.flow, s, self.rate).value() / stage.tube.mean_force(stage.flow).value()
    }

    /// The barrier's push that gives it way at closing speed `speed` over `run` m, and how far it can yet go back along its normal, m.
    fn gives(&self, (speed, run): (f64, f64)) -> (f64, f64) {
        let bent = self.bend.and_then(|b| Some((b, self.stages.get(b.stage)?, self.line?.1)));
        let Some((bend, stage, modulus)) = bent else {
            return (self.force(speed, run) / self.square, (self.stroke() - self.crushed).max(0.0) * self.square);
        };
        let moment =
            stage.side_by_side * stage.tube.folded_moment(stage.flow, modulus, Radians::new(bend.turn)).value();
        let arm = bend.arm * libm::sin(bend.from + bend.turn);
        (if bend.left() > 0.0 { moment * self.hastened(stage, speed) / arm } else { 0.0 }, bend.left())
    }

    /// How far it has gone back along the barrier's normal by what it has folded and bent, m.
    fn given(&self) -> f64 {
        self.crushed * self.square + self.bend.map_or(0.0, |b| b.given())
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

    /// The crushing force at closing speed `speed`, the mean over the next `run` m it folds; 0 once all are folded ([`row_of`]).
    #[must_use]
    pub fn force(&self, speed: f64, run: f64) -> f64 {
        row_of(&self.stages, self.rate, self.crushed, (speed, run))
    }

    /// Sets its crush row for the next step against `barrier`, adding it the first time.
    ///
    /// # Errors
    ///
    /// As [`World::add_external_row`]'s, for a body not in `world`.
    pub fn prepare(&mut self, world: &mut World, barrier: &Barrier) -> Result<(), JointError> {
        let (tip, velocity) = self.tip_motion(world).ok_or(JointError::NoSuchBody)?;
        let height = (tip - barrier.point).dot(barrier.normal);
        let closing = -velocity.dot(barrier.normal);
        self.before = closing;
        // The way it will go into the barrier this step if nothing slows it.
        let step = closing * world.settings().step.value();
        self.lean(world, barrier.normal, (closing, step));
        if height > -self.pressed && self.last_force(world) == 0.0 {
            self.pressed = self.given();
        }
        self.pressed = self.pressed.max(-height);
        if self.bend.is_none() {
            self.crushed = self.crushed.max(self.pressed / self.square);
        }
        (self.cap, self.left) = self.gives((closing, step - (height + self.pressed).max(0.0)));
        // In the step it arrives in, the tubes push only from when it touches.
        let (gap, run) = (height + self.pressed, step);
        self.share = if gap > 0.0 && gap < run { 1.0 - gap / run } else { 1.0 };
        let kind = ExternalKind::Crush { gap, cap: self.cap * self.share, stroke: self.left };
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
            let back = folded / self.cap;
            if let Some(b) = &mut self.bend {
                let cos = (libm::cos(b.from + b.turn) - back / b.arm).max(0.0);
                b.turn = libm::acos(cos) - b.from;
            } else {
                self.crushed = (self.crushed + back / self.square).min(self.stroke());
            }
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
