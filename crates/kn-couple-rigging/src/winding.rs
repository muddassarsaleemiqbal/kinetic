//! A rope's turns on its drum, each with the pull it was wound at (`docs/catalogue/lifting.md`, `winch_drum`).
//!
//! - **It sinks.** A turn wound under load on turns that were wound slack pushes them apart and drops between them. The trade's rule is a tenth of the load on the
//!   turns beneath. It then lies a layer nearer the drum, so a turn's worth of `2π · d √3/2` comes
//!   off it at once: a hung load falls by five rope diameters and is caught, and both turns are crushed.
//! - **It runs off slack.** A drum that pays out faster than its rope is drawn has its outer turns loosened, and the slack lies in loops. Drawn tight again, a loop is a kink: a wire rope
//!   keeps about half of its strength there.
//!
//! **Estimates:** the tenth, and what a crushed turn and a kink cost the rope. Left out: turns that jam so that the drum winds them back the other way, and the bird-cage's look.

use kn_math::det;
use kn_physics::{Drum, RopeId, World};
use kn_units::{Meters, Newtons};

use crate::cable::Cable;

/// The share of its pull a turn needs under it.
const NEEDS: f64 = 0.1;
/// A rope pulled with less than this share of what it breaks at is slack, and with more than the second is tight.
const SLACK: f64 = 1e-3;
const TIGHT: f64 = 0.02;
/// The slack that lies in a loop, by the rope's diameter: one of ten diameters across.
const LOOP: f64 = 31.4;
/// The share of a piece's bends that being crushed, and a kink, take: it is left with 0.94 and 0.53 of its strength.
const CRUSHED: f64 = 0.5;
const KINKED: f64 = 0.83;
/// The most turns kept.
const TURNS: usize = 10_000;

/// The turns on a drum.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Winding {
    rope: RopeId,
    /// A turn's length in the first layer, m, and how many lie side by side.
    turn: f64,
    across: usize,
    /// The pull each was wound at, N, from the drum out.
    wound: Vec<f64>,
    /// The rope on the drum at the last step, m, and what has run off slack since it was last tight.
    held: f64,
    slack: f64,
    /// The most slack there was.
    loops: f64,
    sunk: u32,
    kinks: u32,
}

impl Winding {
    /// The rope on `drum`, all of it wound at `pull`; `None` for a rope not in the world.
    #[must_use]
    pub fn new(world: &World, cable: &Cable, drum: &Drum, pull: Newtons) -> Option<Self> {
        let rope = cable.rope;
        let held = world.rope_spooled(rope)?.value();
        let turn = core::f64::consts::TAU * drum.radius.value();
        let across = count(drum.width / cable.make.diameter).max(1);
        let wound = vec![pull.value(); count(held / turn)];
        Some(Self { rope, turn, across, wound, held, slack: 0.0, loops: 0.0, sunk: 0, kinks: 0 })
    }

    /// How many turns have sunk, and how many kinks the rope has.
    #[must_use]
    pub const fn harm(&self) -> (u32, u32) {
        (self.sunk, self.kinks)
    }

    /// The pull its outermost turn was wound at.
    #[must_use]
    pub fn outside(&self) -> Newtons {
        Newtons::new(self.wound.last().copied().unwrap_or(0.0))
    }

    /// After a step of the world: the turns that came on or went off, what sank, and what was drawn into a kink. True when a turn sank.
    pub fn step(&mut self, world: &mut World, cable: &mut Cable) -> bool {
        let (Some(held), Some(pull)) = (world.rope_spooled(self.rope), world.rope_tension(self.rope, 0)) else {
            return false;
        };
        let (held, pull) = (held.value(), pull.value());
        let off = self.held - held;
        self.held = held;
        let from_end = world.rope_length(self.rope).unwrap_or(Meters::new(0.0));
        let breaks = cable.make.breaks.value();
        if pull < SLACK * breaks {
            // The turns on the drum open as it runs on under them.
            self.slack = det::max(self.slack + off, 0.0);
            self.loops = det::max(self.loops, self.slack);
            if self.loops > LOOP * cable.make.diameter.value() {
                let loose = (count(self.loops / self.turn) + 1).min(self.across);
                self.wound.iter_mut().rev().take(loose).for_each(|t| *t = 0.0);
            }
        } else if pull > TIGHT * breaks {
            if self.loops > LOOP * cable.make.diameter.value() {
                cable.hurt(from_end, KINKED);
                self.kinks += 1;
            }
            (self.slack, self.loops) = (0.0, 0.0);
        }
        let now = count(held / self.turn);
        if now <= self.wound.len() {
            self.wound.truncate(now);
            return false;
        }
        self.wound.push(pull);
        let under = self.wound.len().checked_sub(1 + self.across).and_then(|i| self.wound.get_mut(i));
        let Some(under) = under.filter(|t| **t < NEEDS * pull) else { return false };
        *under = pull;
        self.sunk += 1;
        let drop = core::f64::consts::TAU * 0.5 * det::sqrt(3.0) * cable.make.diameter.value();
        let fell = world.sink_rope(self.rope, Meters::new(drop)).value();
        // Not run off: only lower on the drum.
        self.held -= fell;
        cable.hurt(from_end, CRUSHED);
        true
    }
}

/// How many whole ones `x` is.
fn count(x: f64) -> usize {
    (1..=TURNS).find(|&n| f64::from(u32::try_from(n).unwrap_or(u32::MAX)) > x).unwrap_or(TURNS) - 1
}
