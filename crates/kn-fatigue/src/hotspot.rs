//! A fatigue hot-spot: a weld toe, bolt hole or boom seam whose stress history it counts into a Miner sum.
//!
//! Each closed rainflow cycle adds 1 / N(Δσ_eff) to the Palmgren–Miner sum (Miner 1945, *J. Appl. Mech.* 12(3),
//! A159–A164), kept in `f64`: at 3 × 10⁷ cycles to failure an `f32` sum would lose most of each increment. Over a
//! repeated duty, such as a crane's lifts, the hot-spot keeps the damage rate of its last whole duty cycle, and a
//! time skip integrates that rate in closed form instead of replaying the cycles. Miner's sum is linear in the
//! cycles, so integrating segment by segment is exact for any order of segments.

use kn_math::det;
use kn_units::{Hertz, Pascals, Seconds};

use crate::crack::{Stage, VISIBLE};
use crate::rainflow::Rainflow;
use crate::sn::Detail;

/// The rainflow gate as a share of the detail's cut-off range: far below any range that can do damage.
const GATE_SHARE: f64 = 0.25;

/// One stretch of a time skip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    /// How long it lasts.
    pub duration: Seconds,
    /// The share of that time spent running the recorded duty, 0 when parked and 1 when working throughout.
    pub share: f64,
}

/// What happened to a hot-spot during a time skip, counted from the skip's start.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Skip {
    /// When its crack became visible, if it did.
    pub cracked_after: Option<Seconds>,
    /// When it broke through, if it did, at once where it was broken before; the skip stops there.
    pub fractured_after: Option<Seconds>,
}

/// A fatigue hot-spot.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HotSpot {
    /// Its detail: the S–N curve and the mean-stress correction.
    pub detail: Detail,
    /// The streaming rainflow count of its stress.
    rainflow: Rainflow,
    /// The Palmgren–Miner sum of its closed cycles.
    damage: f64,
    /// The sum when the last duty cycle ended.
    mark: f64,
    /// The damage rate over the last whole duty cycle.
    rate: Hertz,
}

impl HotSpot {
    /// An undamaged hot-spot, its rainflow gated at a quarter of its detail's cut-off range.
    #[must_use]
    pub fn new(detail: Detail) -> Self {
        let gate = detail.curve.cutoff() * GATE_SHARE;
        Self { detail, rainflow: Rainflow::new(gate), damage: 0.0, mark: 0.0, rate: Hertz::new(0.0) }
    }

    /// Takes the next sample of its stress.
    pub fn sample(&mut self, stress: Pascals) {
        let detail = self.detail;
        let damage = &mut self.damage;
        self.rainflow.sample(stress, |cycle| *damage += cycle.count * detail.damage(cycle.range, cycle.mean));
    }

    /// The Miner sum of the cycles closed so far.
    #[must_use]
    pub const fn damage(&self) -> f64 {
        self.damage
    }

    /// The Miner sum with the open residue counted as half cycles, as at the end of a history.
    #[must_use]
    pub fn damage_with_residue(&self) -> f64 {
        let mut total = self.damage;
        self.rainflow.residue(|cycle| total += cycle.count * self.detail.damage(cycle.range, cycle.mean));
        total
    }

    /// Where its crack stands.
    #[must_use]
    pub fn stage(&self) -> Stage {
        Stage::at(self.damage)
    }

    /// Marks the end of one whole duty cycle that lasted `duration`, and keeps its damage rate for time skips.
    pub fn end_duty_cycle(&mut self, duration: Seconds) {
        if duration.value() > 0.0 {
            self.rate = Hertz::new((self.damage - self.mark) / duration.value());
        }
        self.mark = self.damage;
    }

    /// The damage rate of the last whole duty cycle.
    #[must_use]
    pub const fn duty_rate(&self) -> Hertz {
        self.rate
    }

    /// Skips `elapsed` of calendar time through these segments, in order, at the recorded duty rate; any time
    /// past the segments' end is idle. Stops at fracture.
    pub fn advance_calendar(&mut self, elapsed: Seconds, segments: &[Segment]) -> Skip {
        let mut skip = Skip::default();
        if self.damage >= 1.0 {
            skip.fractured_after = Some(Seconds::new(0.0));
            return skip;
        }
        let mut clock = 0.0;
        for segment in segments {
            let span = det::min(segment.duration.value(), elapsed.value() - clock);
            if span <= 0.0 {
                break;
            }
            let rate = self.rate.value() * det::max(segment.share, 0.0);
            let reached = self.damage + rate * span;
            if self.damage < VISIBLE && reached >= VISIBLE {
                skip.cracked_after = Some(Seconds::new(clock + (VISIBLE - self.damage) / rate));
            }
            if reached >= 1.0 {
                skip.fractured_after = Some(Seconds::new(clock + (1.0 - self.damage) / rate));
                self.damage = 1.0;
                self.mark = 1.0;
                return skip;
            }
            self.damage = reached;
            clock += span;
        }
        self.mark = self.damage;
        skip
    }
}

#[cfg(test)]
mod tests;
