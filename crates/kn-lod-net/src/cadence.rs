//! A network's step cadence at a coarser tier (`lod-networks.md` §5): it steps only on the master ticks where
//! `tick % divisor == phase`, the phase its cluster's persistent id modulo the divisor so a fleet's reduced networks
//! spread over the frame's ticks, and each step covers exactly the ticks since its last, so no time is lost or doubled
//! when the divisor changes. Promoted to a finer cadence, it first catches up the ticks since its last step at once.
//!
//! The cadence is a whole network's, which each vehicle owns: a reduced component inside a shared network waits for a
//! component-level hook in `kn-net-core`.

/// When a network steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Cadence {
    divisor: u64,
    phase: u64,
    /// The master tick its state stands at.
    last: u64,
}

impl Cadence {
    /// A network standing at master tick `now`, stepped every `divisor` ticks (1, 4, 8 or 24: 240, 60, 30 and 10 Hz)
    /// at the phase its cluster's id `key` gives.
    #[must_use]
    pub fn new(divisor: u64, key: u64, now: u64) -> Self {
        let divisor = divisor.max(1);
        Self { divisor, phase: key % divisor, last: now }
    }

    /// The ticks its step at master tick `now` covers, if it steps then: those since its last step.
    #[must_use]
    pub fn due(&self, now: u64) -> Option<u64> {
        (now % self.divisor == self.phase && now > self.last).then(|| now - self.last)
    }

    /// Records that it has stepped to master tick `now`.
    pub fn stepped(&mut self, now: u64) {
        self.last = self.last.max(now);
    }

    /// Changes its divisor at master tick `now`; gives the ticks to catch up at once when it becomes finer (a
    /// promotion: its state is brought to `now` before its first step at the new rate), none when it becomes coarser.
    pub fn set_divisor(&mut self, divisor: u64, key: u64, now: u64) -> Option<u64> {
        let finer = divisor.max(1) < self.divisor;
        self.divisor = divisor.max(1);
        self.phase = key % self.divisor;
        (finer && now > self.last).then(|| now - self.last)
    }

    /// The master tick its state stands at.
    #[must_use]
    pub const fn last(&self) -> u64 {
        self.last
    }
}
