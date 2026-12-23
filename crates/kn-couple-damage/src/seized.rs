//! A bolt that rust has seized (`damage-wear-wear-faults.md` §3.2 item 2): what it takes to undo it, and whether it turns
//! or its shank twists off first.
//!
//! - **Clean**, it takes the torque that overcomes its threads' and its head's friction less what the thread's own lead
//!   gives back: `F (d₂ μ_G / (2 cos 30°) + r_km μ_K − P / 2π)` (VDI 2230-1:2015 §5.4.2).
//! - **Rusted**, its threads fill. Rust takes up 2.1 times the iron it came from (hematite's Pilling–Bedworth ratio), so a
//!   loss `δ` on both flanks closes `2 · 1.1 δ` of the thread's play, 6 % of its pitch in a 6H/6g pair (M12's mean 0.21 mm
//!   across the pitch diameter is 0.105 mm between the flanks). The share it fills is bonded: `τ π d₂ L · d₂ / 2` more
//!   over the engaged length `L`, with `τ` 30 MPa (chosen, so that a rust-bound M12 of mild steel twists off about as it
//!   would turn, and one of class 8.8 in a nut still turns, as workshops find them). Penetrating oil left to soak halves the bond (chosen).
//! - **It snaps** where the torque at its threads passes what its shank holds, plastic through and through:
//!   `0.577 f_ub π d_s³ / 12`, `d_s` its stress area's diameter. A stud snaps off in the hole, a repair of its own.

use kn_corrosion::{Class, Segment, Surface};
use kn_fault::{Fault, Fix, Inspect, Reading, Tool};
use kn_math::det;
use kn_structure::Bolt;
use kn_units::{Meters, NewtonMeters, Newtons, Pascals, Seconds};

/// The rust's volume over the iron's, less one.
pub(crate) const SWELLS: f64 = 1.1;
/// A thread's play between its flanks over its pitch.
const PLAY: f64 = 0.06;
/// The rust's hold on the threads it fills, and what penetrating oil leaves of it.
pub(crate) const BOND: Pascals = Pascals::new(30e6);
const OILED: f64 = 0.5;
/// The share filled at which a workshop would call it seized.
const SEIZED: f64 = 0.5;

/// A tightened bolt, rusting.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RustedBolt {
    /// The bolt.
    pub bolt: Bolt,
    /// Its preload.
    pub preload: Newtons,
    /// The length of thread in its nut or hole.
    pub engaged: Meters,
    /// Its threads' surface: a zinc coat rusts nothing until it is gone.
    pub surface: Surface,
    /// Whether penetrating oil has soaked into it.
    pub oiled: bool,
    /// Whether it has been twisted off.
    snapped: bool,
}

/// What a spanner on it does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Undoing {
    /// It holds.
    Holds,
    /// It turns, and is undone.
    Turns,
    /// Its shank has twisted off.
    Snaps,
}

impl RustedBolt {
    /// `bolt` at `preload`, `engaged` deep, its threads' surface as `surface`.
    #[must_use]
    pub const fn new(bolt: Bolt, preload: Newtons, engaged: Meters, surface: Surface) -> Self {
        Self { bolt, preload, engaged, surface, oiled: false, snapped: false }
    }

    /// `step` passes in air of `class`.
    pub fn tick(&mut self, step: Seconds, class: Class) {
        self.surface.tick(step, class);
    }

    /// `elapsed` passes at once through `segments` ([`Surface::advance_calendar`]).
    pub fn advance_calendar(&mut self, elapsed: Seconds, segments: &[Segment]) {
        self.surface.advance_calendar(elapsed, segments);
    }

    /// The share of its threads' play that rust fills, 0 to 1.
    #[must_use]
    pub fn filled(&self) -> f64 {
        (2.0 * SWELLS * self.surface.loss().value() / (PLAY * self.bolt.pitch.value())).min(1.0)
    }

    /// The torque its rust adds to its threads'.
    #[must_use]
    pub fn bond(&self) -> NewtonMeters {
        let d = self.bolt.pitch_diameter.value();
        let oil = if self.oiled { OILED } else { 1.0 };
        NewtonMeters::new(
            oil * BOND.value() * self.filled() * core::f64::consts::PI * d * self.engaged.value() * d / 2.0,
        )
    }

    /// The torque its threads resist undoing with, and its head's besides.
    fn resists(&self) -> (f64, f64) {
        let (bolt, preload) = (&self.bolt, self.preload.value());
        let d = bolt.pitch_diameter.value();
        let lead = bolt.pitch.value() / core::f64::consts::TAU;
        let thread = d * bolt.thread_friction / (2.0 * det::cos(core::f64::consts::FRAC_PI_6));
        (preload * (thread - lead) + self.bond().value(), preload * bolt.head_radius.value() * bolt.head_friction)
    }

    /// The torque that undoes it, if its shank holds.
    #[must_use]
    pub fn undoes(&self) -> NewtonMeters {
        let (thread, head) = self.resists();
        NewtonMeters::new((thread + head).max(0.0))
    }

    /// The torque at the head that twists its shank off.
    #[must_use]
    pub fn twists_off(&self) -> NewtonMeters {
        let across = det::sqrt(4.0 * self.bolt.stress_area.value() / core::f64::consts::PI);
        let shank = 0.577 * self.bolt.ultimate.value() * core::f64::consts::PI * across * across * across / 12.0;
        NewtonMeters::new(shank + self.resists().1)
    }

    /// A spanner puts `torque` on it to undo it.
    pub fn undo(&mut self, torque: NewtonMeters) -> Undoing {
        let (turns, snaps) = (self.undoes().value(), self.twists_off().value());
        if self.snapped || (torque.value() >= snaps && snaps < turns) {
            self.snapped = true;
            self.preload = Newtons::new(0.0);
            Undoing::Snaps
        } else if torque.value() >= turns {
            self.preload = Newtons::new(0.0);
            Undoing::Turns
        } else {
            Undoing::Holds
        }
    }
}

impl Inspect for RustedBolt {
    fn faults(&self, found: &mut Vec<Fault>) {
        let plain = if self.snapped {
            "twisted off, its stud left in the hole: drill it out and tap the hole again"
        } else if self.filled() >= SEIZED {
            "rusted fast in its threads: soak it with penetrating oil before a breaker bar goes on it"
        } else {
            return;
        };
        found.push(Fault {
            part: "bolt",
            plain,
            tools: &[Tool::TORCH, Tool::WRENCH],
            reading: Reading::Share(self.filled()),
            fix: Fix::Repair,
        });
    }
}
