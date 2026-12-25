//! Turning while walking: the way a person faces changes a step at a time (`docs/decisions.md` §582); standing, on the
//! spot ([`super::spot`]).
//!
//! Each step has one heading, set as it is planned: turned toward the heading asked by at most
//! [`OPEN_STEP`] when the foot on the inside of the turn swings (it steps out into the turn) and [`CROSS_STEP`] when
//! the outside one does (it would cross the stance foot), both less at speed. The balance laws hold for the whole of a
//! step in that heading's frame; the pelvis turns to it at [`PELVIS_RATE`] over the stance hip, and the swing foot in
//! the air at [`SOLE_RATE`], so it lands pointing the new way. A sharp turn slows a fast walk to [`SHARP_SPEED`].

use kn_math::{DQuat, DVec3, det};
use kn_physics::World;
use kn_units::MetersPerSecond;

use crate::rig::Person;
use crate::step::{Gait, Phase, flat};

/// Under this a heading counts as faced, rad: rounding, not a turn.
pub(crate) const FACED: f64 = 1e-6;
/// The most a step's heading turns when its foot swings on the inside of the turn, rad: 20° (estimate,
/// `docs/decisions.md` §582).
const OPEN_STEP: f64 = 0.35;
/// The same when it swings on the outside, rad (estimate, §582).
const CROSS_STEP: f64 = 0.15;
/// The speed over which a step turns less, in proportion, m/s (estimate, §582): the push across the heading a turn
/// takes grows with the speed.
const FULL_TURN_SPEED: f64 = 0.55;
/// The share of it a step turns bent, and for some steps after ([`Person::lately_bent`]; tried, §1266, §1501).
const BENT: f64 = 0.85;
/// How fast the pelvis turns to its step's heading, rad/s (estimate, §582).
const PELVIS_RATE: f64 = 0.7;
/// How fast a foot in the air turns, rad/s (estimate, §582).
const SOLE_RATE: f64 = 3.0;
/// The turn left over which a fast walk slows, rad (estimate, §582), and the speed it slows to, m/s.
const SHARP: f64 = 0.3;
const SHARP_SPEED: f64 = 1.2;

/// The turn about +y from `from` to `to`, both level, rad: positive to the left.
pub(crate) fn between(from: DVec3, to: DVec3) -> f64 {
    det::atan2(from.cross(to).y, from.dot(to))
}

impl Person {
    /// The way the person is set to face: level, unit. The pelvis's drives hold it, so it is where they aim, not where
    /// the pelvis swings to within a step.
    #[must_use]
    pub fn heading(&self) -> DVec3 {
        self.facing()
    }

    /// Turns the way the person faces by `by` rad about +y: the pelvis's upright and every segment's rest in the world.
    pub(crate) fn face(&mut self, by: f64) {
        let turn = DQuat::from_rotation_y(by);
        self.upright = turn * self.upright;
        for q in &mut self.spawned {
            *q = turn * *q;
        }
    }

    /// The swing foot turned toward `heading` in the air, by a step of the world.
    pub(super) fn turn_sole(&mut self, world: &World, heading: DVec3) {
        if let Gait::Swinging(sw) = &mut self.gait
            && sw.phase != Phase::Shift
        {
            let toes = flat(sw.sole * DVec3::X).normalize_or(heading);
            let most = SOLE_RATE * world.settings().step.value();
            sw.sole = DQuat::from_rotation_y(det::clamp(between(toes, heading), -most, most)) * sw.sole;
        }
    }

    /// The heading of the walk's step under way: turned toward `asked` as the next step comes to be planned, and the
    /// pelvis and the swing foot turned toward it by a step of the world.
    pub(super) fn step_heading(&mut self, world: &World, asked: DVec3) -> DVec3 {
        let now = self.facing();
        let last = self.course.unwrap_or(now);
        if between(last, asked).abs() < FACED && between(now, asked).abs() < FACED {
            if let Some(w) = self.walk.as_mut().filter(|w| w.next.is_none()) {
                w.turned = false;
            }
            self.course = Some(asked);
            return asked;
        }
        let next = match self.gait {
            Gait::Standing => Some(1),
            Gait::Swinging(sw) if sw.phase == Phase::Shift && self.walk.is_some_and(|w| w.next.is_none()) => {
                Some(sw.side)
            }
            _ => None,
        };
        let heading = match next.filter(|_| self.walk.is_none_or(|w| w.going)) {
            Some(side) => {
                let left = between(last, asked);
                if let Some(w) = self.walk.as_mut() {
                    w.turned = left.abs() > FACED;
                }
                let most = if (side == 0) == (left > 0.0) { OPEN_STEP } else { CROSS_STEP };
                let speed = self.walk.map_or(0.0, |w| w.cadence.speed.value());
                let most = most * det::min(1.0, FULL_TURN_SPEED / det::max(speed, FULL_TURN_SPEED));
                // Bent they turn less at a step, and for some steps after, and not before they are as low, or as tall, as they are to be (§1266).
                let bent = match self.crouched_by().value() > 0.0 {
                    true if self.crouched_to_walk() => BENT,
                    true => 0.0,
                    false if self.lately_bent() => BENT,
                    false => 1.0,
                };
                let most = most * bent;
                if left.abs() <= most { asked } else { DQuat::from_rotation_y(det::clamp(left, -most, most)) * last }
            }
            None => last,
        };
        self.course = Some(heading);
        let most = PELVIS_RATE * world.settings().step.value();
        self.face(det::clamp(between(now, heading), -most, most));
        self.turn_sole(world, heading);
        heading
    }

    /// The speed a walk turning toward `asked` goes at, of `speed` asked for: no faster than [`SHARP_SPEED`] in a sharp
    /// turn.
    pub(super) fn turning_speed(&self, asked: DVec3, speed: MetersPerSecond) -> MetersPerSecond {
        let sharp = between(self.course.unwrap_or_else(|| self.facing()), asked).abs() > SHARP;
        if self.walk.is_some() && sharp { MetersPerSecond::new(det::min(speed.value(), SHARP_SPEED)) } else { speed }
    }
}
