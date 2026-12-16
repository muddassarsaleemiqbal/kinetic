//! An anti-two-block switch: the hoist's upward travel limiter that a mobile crane carries by EN 13000 (*Cranes —
//! Mobile cranes*, 2010+A1:2014, its hoist limiting devices), read from the length of the span between the boom
//! head and the hook block.
//!
//! On a crane it is a weight hung on a chain round the hoist rope under the boom head: the hook block lifts the
//! weight, the switch opens, and the controls stop hoisting up (and booming out, telescoping out) while lowering
//! stays free. Here it is a sensor and nothing else: the span's length is read after the step, the switch's state
//! is the controls' to act on, and the rope's rows do not change with it. A winch that the controls do not stop
//! hauls the block into the head, and the block's contact with the head carries the pull, as on a crane whose
//! switch has failed (#64).

use kn_units::Meters;

/// A two-block switch on one span of a rope, with a trip length and a longer reset length so it does not chatter
/// as the block rides on the span's stretch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TwoBlock {
    /// The span it reads, by index (the one from the head's sheave to the block).
    pub span: usize,
    /// The span's length at or under which it trips.
    pub trip: Meters,
    /// The span's length over which it resets, at least the trip's.
    pub reset: Meters,
    tripped: bool,
}

impl TwoBlock {
    /// A switch on `span` that trips at `trip` and resets over `reset` (raised to `trip` if shorter), reset to start.
    #[must_use]
    pub fn new(span: usize, trip: Meters, reset: Meters) -> Self {
        let reset = Meters::new(kn_math::det::max(reset.value(), trip.value()));
        Self { span, trip, reset, tripped: false }
    }

    /// Reads the span's `length` now and returns whether the switch is tripped: trips at or under the trip length,
    /// resets over the reset length, and holds its state between. A length that is not finite (no reading) trips
    /// it: a limiter fails safe.
    pub fn update(&mut self, length: Meters) -> bool {
        let l = length.value();
        if !l.is_finite() || l <= self.trip.value() {
            self.tripped = true;
        } else if l > self.reset.value() {
            self.tripped = false;
        }
        self.tripped
    }

    /// Whether the switch is tripped, as last read.
    #[must_use]
    pub fn tripped(&self) -> bool {
        self.tripped
    }
}

#[cfg(test)]
mod tests {
    use super::TwoBlock;
    use kn_units::Meters;

    /// It trips at its trip length, holds through the band between trip and reset, and resets past the reset; no
    /// reading trips it.
    #[test]
    fn the_switch_trips_at_its_length_and_resets_past_its_band() {
        let mut s = TwoBlock::new(1, Meters::new(0.5), Meters::new(0.6));
        let read =
            [(1.0, false), (0.55, false), (0.5, true), (0.45, true), (0.58, true), (0.61, false), (f64::NAN, true)];
        for (length, tripped) in read {
            assert_eq!(s.update(Meters::new(length)), tripped, "at {length} m");
            assert_eq!(s.tripped(), tripped);
        }
        assert_eq!(TwoBlock::new(0, Meters::new(0.5), Meters::new(0.2)).reset, Meters::new(0.5));
    }
}
