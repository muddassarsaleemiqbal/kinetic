//! How a frequency drive keeps itself and its motor whole (`machines-electric.md` §3.2; Hughes & Drury, *Electric
//! Motors and Drives*, 5th ed., §8.3; IEC 61800-2's 150 % for 60 s duty).
//!
//! - **Folding back.** Past half as much again as its rating the drive takes its frequency down, so an overloaded motor
//!   turns slower on the same current instead of pulling out, and gives it back as the current falls.
//! - **The hard limit.** A step of load outruns that, and its transistors stand no more than twice the rating: past it
//!   the voltage goes down at once.
//! - **Hot devices.** Its rating goes down with what they are allowed (`heatsink`), and it trips with them.
//! - **The overload trip.** Its count of the current warms and cools as the motor does, `τ θ' = (I / I_r)² − θ`, and
//!   trips at the heat of 1.15 times the rating held for good. From rated running, 1.5 times trips in 60 s.

use kn_units::{Amps, Hertz, Seconds};

/// The current it folds back at and its hard limit, of its rating.
const HOLDS: f64 = 1.5;
const HARD: f64 = 2.0;
/// How fast its frequency goes down for each rating of current over, Hz/s, and the fastest it gives it back.
const FOLDS: f64 = 200.0;
const GIVES: f64 = 10.0;
/// The overload's time constant, s, and the heat it trips at.
const WARMS: f64 = 201.0;
const TRIPS: f64 = 1.15 * 1.15;

/// A drive's current limit and overload trip.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CurrentLimit {
    /// Its rated output current.
    pub rated: Amps,
    /// Whether the overload trip is set.
    pub guards: bool,
    /// The frequency taken off, Hz.
    taken: f64,
    /// The share of its voltage left.
    share: f64,
    heat: f64,
    tripped: bool,
    /// The share of its limits its devices' heat leaves it.
    #[serde(default = "whole")]
    allowed: f64,
}

/// All of them.
const fn whole() -> f64 {
    1.0
}

impl CurrentLimit {
    /// A drive rated at `rated`, cold.
    #[must_use]
    pub const fn new(rated: Amps) -> Self {
        Self { rated, guards: true, taken: 0.0, share: 1.0, heat: 0.0, tripped: false, allowed: 1.0 }
    }

    /// Has its limits be the share `allowed` of what they were: none at all trips it.
    pub const fn allow(&mut self, allowed: f64) {
        self.allowed = allowed.clamp(0.0, 1.0);
        self.tripped |= self.allowed <= 0.0;
    }

    /// The frequency to put out for `set`, no lower than `least`, and the share of its law's voltage, the motor having
    /// taken `current` over the last step of `dt`. Nothing once tripped.
    pub fn output(&mut self, (set, least): (Hertz, Hertz), current: Amps, dt: Seconds) -> (Hertz, f64) {
        let (h, i) = (dt.value(), current.value().abs() / kn_math::det::max(self.rated.value(), 1e-9));
        self.heat += (i * i - self.heat) * (1.0 - kn_math::det::exp(-h / WARMS));
        self.tripped |= self.guards && self.heat >= TRIPS;
        if self.tripped {
            return (least, 0.0);
        }
        let room = kn_math::det::max(set.value() - least.value(), 0.0);
        let by = kn_math::det::max((i - HOLDS * self.allowed) * FOLDS, -GIVES) * h;
        self.taken = kn_math::det::clamp(self.taken + by, 0.0, room);
        // Current goes nearly as the voltage: down at once, back up over some steps.
        let wants = if i > 0.0 { kn_math::det::min(self.share * HARD * self.allowed / i, 1.0) } else { 1.0 };
        self.share = if wants < self.share { wants } else { self.share + 0.1 * (wants - self.share) };
        (Hertz::new(set.value() - self.taken), self.share)
    }

    /// Whether it is holding its motor back.
    #[must_use]
    pub fn limiting(&self) -> bool {
        self.taken > 0.0 || self.share < 0.999
    }

    /// Its overload's heat as a share of what trips it.
    #[must_use]
    pub fn heat(&self) -> f64 {
        self.heat / TRIPS
    }

    /// Whether it has tripped.
    #[must_use]
    pub const fn tripped(&self) -> bool {
        self.tripped
    }

    /// Resets it, to start again; its heat stays.
    pub const fn reset(&mut self) {
        self.tripped = false;
        self.taken = 0.0;
        self.share = 1.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);

    /// How long at `times` its rating it takes to trip after an hour at rated, s; `None` in an hour.
    fn trips(times: f64) -> Option<f64> {
        let mut l = CurrentLimit::new(Amps::new(20.0));
        let set = (Hertz::new(50.0), Hertz::new(0.5));
        for _ in 0..240 * 3600 {
            l.output(set, Amps::new(20.0), DT);
        }
        (1..240_u32 * 3600).find_map(|n| {
            l.output(set, Amps::new(20.0 * times), DT);
            l.tripped().then(|| f64::from(n) / 240.0)
        })
    }

    /// The duty drives are sold by: from rated running, 150 % for 60 s; and 110 % for good.
    #[test]
    fn it_carries_half_as_much_again_for_a_minute() {
        let at = trips(1.5).unwrap();
        println!("150 %: {at:.1} s; 200 %: {:?}", trips(2.0));
        assert!((at - 60.0).abs() < 1.0, "{at} s");
        assert!(trips(1.1).is_none());
        assert!(trips(2.0).unwrap() < 30.0);
    }

    /// Over the limit its frequency goes down, faster the further over, and past twice the rating its voltage does; back
    /// under, both come back; under it nothing is taken.
    #[test]
    fn it_folds_back_and_gives_it_back() {
        let mut l = CurrentLimit::new(Amps::new(20.0));
        let set = (Hertz::new(50.0), Hertz::new(0.5));
        let mut run = |amps: f64, steps: u32| {
            let mut out = (Hertz::ZERO, 0.0);
            for _ in 0..steps {
                out = l.output(set, Amps::new(amps), DT);
            }
            (out.0.value(), out.1)
        };
        assert_eq!(run(29.0, 240), (50.0, 1.0));
        let (f, v) = run(34.0, 60);
        assert!((f - 40.0).abs() < 1e-9 && v == 1.0, "0.2 of its rating over for a quarter of a second: {f} Hz");
        assert!(run(80.0, 1).1 < 0.51);
        let (f, v) = run(20.0, 1200);
        assert!((f - 50.0).abs() < 1e-9 && v > 0.999, "{f} Hz, {v}");
    }
}
