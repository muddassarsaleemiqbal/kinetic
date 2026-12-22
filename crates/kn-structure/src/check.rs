//! When a group's welds are checked against their strength.
//!
//! A check solves the group's frame ([`crate::Frame`]), the welds' whole cost, so it need not run every step: a
//! load that builds up over several steps is caught by a check every [`Schedule::every`] steps. An impact's load
//! comes and goes within a step or two and would slip between such checks, so a group is also checked at once on
//! any step whose sharpest load (a contact's or a joint's force on its body) passes [`Schedule::jump`] times the
//! sharpest at its last check. The frame is linear, so a member's load moves in proportion with loads that keep
//! their pattern: between checks it rises by at most the jump unless the loads change their pattern within a few
//! steps, which a body's loads do only at an impact, a new contact or a break, each a sharp load of its own.

use kn_units::Newtons;

/// How often a group's welds are checked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Schedule {
    /// Steps between checks: 4 is 60 Hz at the coupled 240 Hz.
    pub every: u64,
    /// The rise in the sharpest load since the last check, as a multiple of it, that calls for a check at once.
    pub jump: f64,
}

/// A check at 60 Hz of a 240 Hz step, and at once on a sharpest load a quarter above the last check's.
pub const SIXTY_HERTZ: Schedule = Schedule { every: 4, jump: 1.25 };

/// One group's last check.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Watch {
    /// The step it was last checked at, none before its first.
    step: Option<u64>,
    /// Its sharpest load then.
    peak: Newtons,
}

impl Schedule {
    /// Whether a group last checked as `watch` is due at `step`, its sharpest load now `peak`.
    #[must_use]
    pub fn due(&self, watch: &Watch, step: u64, peak: Newtons) -> bool {
        match watch.step {
            None => true,
            Some(last) => step >= last.saturating_add(self.every) || peak.value() > self.jump * watch.peak.value(),
        }
    }
}

impl Watch {
    /// Records a check at `step` with the sharpest load `peak`.
    pub fn checked(&mut self, step: u64, peak: Newtons) {
        self.step = Some(step);
        self.peak = peak;
    }
}

#[cfg(test)]
mod tests;
