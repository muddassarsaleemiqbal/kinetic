//! What mains current through the body does to it, from hand to feet, by how much there is and for how long.
//!
//! - **Felt** from about a milliampere (Dalziel, "Electric shock hazard", IEEE Spectrum 9(2), 1972: 1.1 mA for the middle man at 50 to 60 Hz), and the hand is
//!   drawn away.
//! - **Held** from 9 mA: the forearm's muscles are in cramp, those that shut the hand outpull those that open it, and 99.5 men in a hundred can still let go
//!   just under it (Dalziel and Lee, "Reevaluation of lethal electric currents", IEEE Trans. Industry and General Applications IGA-4, 1968).
//! - **No breath** from some 25 mA through the chest, its muscles in cramp as well (Lee, in the same survey: 20 to 30 mA).
//! - **The heart** fibrillates past `0.165/√t` A for a man of 70 kg (Dalziel's, one in two hundred, for shocks of 8 ms to 5 s): a given `∫ I² dt`. Longer ones are
//!   no worse than five seconds, so what counts fades over that long.
//!
//! The four are as sources give them for alternating current of 50 or 60 Hz; direct current takes three to five times as much.

use kn_units::{Amps, Seconds};

const FELT: f64 = 1.1e-3;
const HELD: f64 = 9e-3;
const CHEST: f64 = 25e-3;
/// `∫ I² dt` that stops one heart in two hundred, A²·s, and over how long it counts, s.
const HEART: f64 = 0.165 * 0.165;
const COUNTS: f64 = 5.0;

/// A person's shock, stepped with the current through them.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shock {
    current: f64,
    dose: f64,
    breathless: f64,
    stopped: bool,
}

impl Shock {
    /// A step of `dt` with `current` (RMS) from a hand to the feet.
    pub fn step(&mut self, current: Amps, dt: Seconds) {
        let (i, h) = (current.value().abs(), dt.value());
        self.current = i;
        self.dose += h * (i * i - self.dose / COUNTS);
        self.breathless = if i >= CHEST { self.breathless + h } else { 0.0 };
        self.stopped |= self.dose >= HEART;
    }

    /// Whether they feel it now.
    #[must_use]
    pub fn felt(&self) -> bool {
        self.current >= FELT
    }

    /// Whether the hand is held shut by it, and cannot let go.
    #[must_use]
    pub fn held(&self) -> bool {
        self.current >= HELD
    }

    /// How long they have not been able to breathe for it.
    #[must_use]
    pub const fn breathless(&self) -> Seconds {
        Seconds::new(self.breathless)
    }

    /// How near what they have taken is to what stops a heart, 1 there.
    #[must_use]
    pub fn dose(&self) -> f64 {
        self.dose / HEART
    }

    /// Whether the heart has fibrillated. It does not come back by itself.
    #[must_use]
    pub const fn stopped(&self) -> bool {
        self.stopped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 5 mA is felt and can be let go of, 10 mA cannot, and neither ever stops the heart. 200 mA does in `(165/200)²` = 0.68 s, 0.73 with what fades meanwhile
    /// (`−5 ln(1 − 0.68/5)`), and 200 mA cut off after a protective device's 40 ms has given a seventeenth of that.
    #[test]
    fn how_much_and_how_long() {
        let dt = Seconds::new(1.0 / 240.0);
        let after = |amps: f64, steps: u32| {
            let mut s = Shock::default();
            for _ in 0..steps {
                s.step(Amps::new(amps), dt);
            }
            s
        };
        let (small, more) = (after(5e-3, 24_000), after(10e-3, 24_000));
        assert!(small.felt() && !small.held() && more.held() && !more.stopped() && more.breathless().value() == 0.0);
        let stops = (1..2_000).find(|&n| after(0.2, n).stopped()).map(|n| f64::from(n) * dt.value());
        assert!((stops.unwrap() - 0.733).abs() < 0.01, "{stops:?} s");
        assert!((after(0.2, 10).dose() - 1.0 / 16.4).abs() < 0.002);
    }
}
