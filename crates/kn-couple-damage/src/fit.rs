//! A sliding fit that rust has closed: a brake caliper's piston in its bore, a safety valve's spindle in its guide (`damage-wear-wear-faults.md` §3.2 item 2).
//!
//! Rust takes up 2.1 times the iron it came from ([`super::seized`]), so a loss `δ` on the steel that stands wet closes `1.1 δ` of the clearance round it. The share it fills is bonded, as
//! a rusted thread is, and the part slides only under more than `S = τ f π d L`, `τ` the bond, `f` the share filled, and `L` the length that got wet.
//!
//! Below that it stays where it is, whichever way it is pushed: what comes through it follows the push `F` no nearer than `S` ([`RustedFit::passes`], dry friction in series with
//! a stiff spring). So a piston pressed on by a hard stop comes on late and light, and when the foot is gone it goes on pressing with up to `S`: the wheel drags, and its disc cooks.

use kn_corrosion::{Class, Segment, Surface};
use kn_units::{Meters, Newtons, Seconds};

use super::seized::{BOND, SWELLS};

/// A sliding fit, rusting.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RustedFit {
    /// The sliding part's diameter.
    pub across: Meters,
    /// The length of it that gets wet.
    pub wet: Meters,
    /// The clearance round it.
    pub play: Meters,
    /// Its steel.
    pub surface: Surface,
}

impl RustedFit {
    /// `time` more with the wet behind its seal, in air of `class`.
    pub fn stand(&mut self, time: Seconds, class: Class) {
        self.surface.advance_calendar(time, &[Segment { duration: time, class }]);
    }

    /// The share of its clearance that rust fills.
    #[must_use]
    pub fn filled(&self) -> f64 {
        (SWELLS * self.surface.loss().value() / self.play.value().max(1e-9)).clamp(0.0, 1.0)
    }

    /// What it takes to slide it.
    #[must_use]
    pub fn holds(&self) -> Newtons {
        let round = core::f64::consts::PI * self.across.value() * self.wet.value();
        Newtons::new(BOND.value() * self.filled() * round)
    }

    /// What comes through it to the far end with `push` on it, where `was` came through before.
    #[must_use]
    pub fn passes(&self, push: Newtons, was: Newtons) -> Newtons {
        let (push, holds) = (push.value(), self.holds().value());
        Newtons::new(was.value().clamp(push - holds, push + holds))
    }
}
