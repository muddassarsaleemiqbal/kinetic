//! The player's visits, as a script of the simulation's own state (`docs/design/lod.md` §5.1, L2): in from 4 km at
//! 40 m/s, the driver told to stop on the way; aboard, the machinery set to work, a part deleted and a wagon's end
//! broken off; away again to 4 km, and back.

use super::road::ticks;

/// The most the player flies at, m/s, and what they slow down by to arrive, m/s².
const FAST: f64 = 40.0;
const SLOWING: f64 = 8.0;
/// How far off the driver is told to stop, m.
const CALL: f64 = 1_200.0;
/// How near the cab the player boards, m.
const REACH: f64 = 2.0;
/// How far to the side of the train the player flies, m.
pub(super) const BESIDE: f64 = 6.0;
/// When the part is deleted and the wagon's end broken after boarding, s: scene I's.
const EDITS: [f64; 2] = [2.0, 3.0];

/// Where the player is in a visit.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Phase {
    /// Flying in.
    #[default]
    Coming,
    /// Aboard since this tick.
    Aboard(u64),
    /// Flying away.
    Leaving,
}

/// How a visit goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plan {
    /// How far off the player starts and goes back to, m.
    pub from: f64,
    /// How long they stay aboard, s.
    pub stay: f64,
}

/// What a frame of the visit asks for.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Asked {
    /// The driver told to stop (`true`) or to go on.
    pub(super) stop: Option<bool>,
    /// The machinery set to work (`true`) or to rest.
    pub(super) work: Option<bool>,
    /// The part deleted, and the wagon's end broken.
    pub(super) edits: [bool; 2],
}

/// The player.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Player {
    /// How far ahead of the train's cab they are, m.
    pub(super) gap: f64,
    /// How fast they close on it, m/s.
    pub(super) closing: f64,
    pub(super) phase: Phase,
    /// Visits finished.
    pub(super) visits: u32,
    called: bool,
    done: [bool; 2],
}

impl Player {
    pub(super) const fn new(gap: f64) -> Self {
        Self { gap, closing: 0.0, phase: Phase::Coming, visits: 0, called: false, done: [false; 2] }
    }

    /// `n` ticks on at tick `now`, the train having gone `moved` metres at `speed` in them.
    pub(super) fn go(&mut self, plan: &Plan, (now, n): (u64, u64), (moved, speed): (f64, f64)) -> Asked {
        let h = ticks(n) / 240.0;
        let mut asked = Asked::default();
        match self.phase {
            Phase::Coming => {
                let fly = FAST.min(kn_math::det::sqrt(2.0 * SLOWING * (self.gap - 0.5 * REACH).max(0.0)));
                self.gap -= moved + fly * h;
                self.closing = speed + fly;
                if !self.called && self.gap < CALL {
                    (self.called, asked.stop) = (true, Some(true));
                }
                if self.gap < REACH && speed < 0.01 {
                    (self.phase, self.closing) = (Phase::Aboard(now), 0.0);
                    asked.work = Some(true);
                }
            }
            Phase::Aboard(since) => {
                let aboard = ticks(now - since) / 240.0;
                for ((done, at), out) in self.done.iter_mut().zip(EDITS).zip(&mut asked.edits) {
                    *out = !*done && aboard >= at;
                    *done |= *out;
                }
                if aboard >= plan.stay {
                    (self.phase, self.called) = (Phase::Leaving, false);
                    (asked.stop, asked.work) = (Some(false), Some(false));
                }
            }
            Phase::Leaving => {
                self.gap += FAST * h - moved;
                self.closing = speed - FAST;
                if self.gap >= plan.from {
                    self.phase = Phase::Coming;
                    self.visits += 1;
                }
            }
        }
        asked
    }
}
