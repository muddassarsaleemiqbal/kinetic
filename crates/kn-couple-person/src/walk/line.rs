//! The line a walk keeps (`docs/decisions.md` §1364).
//!
//! A walk is balanced step by step, each foot where the capture point asks for it, and nothing in that says where across its way it goes: a
//! small bias of every step adds up, and a slow walk against a wind of 10 m/s came 1.2 m aside in 12 m. People see where they are going. So
//! the feet of one who has strayed from the line they set out on go a little toward it, the body facing on as it did.

use kn_math::{DQuat, DVec3, det};

use super::Walk;
use crate::step::flat;

/// How far a walk may stray before its feet turn back, m (tried).
const STRAYS: f64 = 0.1;
/// How far they turn, over how much farther it has strayed, rad/m, and the most, rad (tried).
const TURNS_BACK: f64 = 1.0;
const MOST: f64 = 0.15;
/// The rise over a step's run from which the feet go where the ground has them (estimate).
const LEVEL: f64 = 0.05;
/// The cosine of the turn from which a walk is on another line: a degree and a half (estimate).
const SAME: f64 = 0.99966;

/// A walk's line: a place on it and its way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Line {
    at: DVec3,
    way: DVec3,
}

impl Line {
    /// The same line where what it runs over has gone, `to` where a point of that has.
    pub(crate) fn moved(self, to: impl Fn(DVec3) -> DVec3) -> Self {
        Self { at: to(self.at), ..self }
    }
}

impl Walk {
    /// Goes on along `heading` with the body at `c`: on the line it was on, or on a new one where it `turns` or its heading has.
    pub(super) fn keep_line(&mut self, c: DVec3, heading: DVec3, turns: bool) {
        if turns || self.line.is_none_or(|l| l.way.dot(heading) < SAME) {
            self.line = Some(Line { at: flat(c), way: heading });
        }
    }

    /// Turns the next step back toward the line, the middle between the feet at `mid`. Not where the ground `rises` over a step's
    /// run, nor crouched (`bent`): of 384 who went down as they walked 148 fell with their feet turned, and 3 without.
    pub(super) fn steer(&mut self, mid: DVec3, rises: f64, bent: bool) {
        let strayed = self.line.map_or(0.0, |l| (flat(mid) - l.at).dot(DVec3::Y.cross(l.way)));
        let over = strayed - det::clamp(strayed, -STRAYS, STRAYS);
        let free = rises.abs() < LEVEL && !self.lunges && !bent;
        self.steers = if free { det::clamp(-TURNS_BACK * over, -MOST, MOST) } else { 0.0 };
    }

    /// The way the feet go of a walk along `heading`.
    pub(super) fn steered(&self, heading: DVec3) -> DVec3 {
        if self.steers == 0.0 { heading } else { DQuat::from_rotation_y(self.steers) * heading }
    }
}
