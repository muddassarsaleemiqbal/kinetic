//! A packed stern gland (`docs/catalogue/marine.md`, `stern_gear`): rings of greased flax round a turning shaft, squeezed by a nut, that let the sea in a drop at a time.
//!
//! - **It leaks** through what gap the packing leaves on the shaft, as a thin film does: `Q = π d h³ Δp / (12 μ L)`. The nut's squeeze closes the gap, as packing's leak falls away
//!   exponentially with the stress on it (D. F. Denny and D. E. Turnbull, *Proc. IMechE* 174, 1960).
//! - **It rubs**, and the drip is what cools it: `μ σ π d L v`, some tens of watts. Nipped up until it is dry the grease runs, the flax chars and scores the shaft, and it leaks worse
//!   than before ([`Gland::scored`]). So it is set to a few drops a minute with the shaft turning.
//! - **It wears** as it rubs, and wants a quarter of a turn of the nut now and then.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{CubicMetersPerSecond, Kelvin, Meters, MetersPerSecond, PascalSeconds, Pascals, Seconds, Watts};

/// The gap with the nut slack, m, the stress that closes it to a third, Pa, what a full turn of the nut adds, Pa (estimates for flax that give the trade's few drops a minute at a
/// turn and a half).
const GAP: f64 = 150e-6;
const CLOSES: f64 = 26.7e3;
const TURN: f64 = 40e3;
/// Greased flax on bronze, and once its grease has run.
const RUBS: [f64; 2] = [0.08, 0.35];
/// What carries its heat away by the shaft and the tube, W/K, and what it holds, J/K, for a shaft of 50 mm (estimates); it goes with the size.
const COOLS: f64 = 2.5;
const HOLDS: f64 = 400.0;
/// Where its grease runs, K, and where the flax chars, K.
const RUNS: f64 = 343.15;
const CHARS: f64 = 473.15;
/// How fast it wears, m of gap a metre slid under a pascal: a turn of the nut in some 200 hours' running (an estimate).
const WEARS: f64 = 6e-17;
/// A drop, m³, and sea water's heat, J/(m³·K).
const DROP: f64 = 5e-8;
const SEA: f64 = 4.1e6;

/// A gland on a shaft.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gland {
    /// The shaft's diameter, and the packing's length on it.
    pub shaft: Meters,
    /// See `shaft`.
    pub long: Meters,
    turns: f64,
    worn: f64,
    scored: f64,
    own: f64,
    dry: bool,
}

impl Gland {
    /// Four rings of 8 mm flax on a 50 mm shaft, its nut `turns` round from slack, as warm as `sea`.
    #[must_use]
    pub const fn new(turns: f64, sea: Kelvin) -> Self {
        Self {
            shaft: Meters::new(0.05),
            long: Meters::new(0.032),
            turns,
            worn: 0.0,
            scored: 0.0,
            own: sea.value(),
            dry: false,
        }
    }

    /// Turns the nut by so much more, or back.
    pub fn nip(&mut self, turns: f64) {
        self.turns = det::max(self.turns + turns, 0.0);
    }

    /// Packs it anew; the score on the shaft stays.
    pub const fn pack(&mut self, turns: f64) {
        (self.turns, self.worn, self.dry) = (turns, 0.0, false);
    }

    /// What the packing presses on the shaft with.
    fn stress(&self) -> f64 {
        TURN * self.turns
    }

    fn gap(&self) -> f64 {
        GAP * det::exp(-self.stress() / CLOSES) + self.worn + self.scored
    }

    /// What comes in past it from a sea that stands `over` it at its depth.
    #[must_use]
    pub fn leaks(&self, over: Pascals, sea: PascalSeconds) -> CubicMetersPerSecond {
        let h = self.gap();
        let q = PI * self.shaft.value() * h * h * h * det::max(over.value(), 0.0)
            / (12.0 * sea.value() * self.long.value());
        CubicMetersPerSecond::new(q)
    }

    /// The same in drops a minute.
    #[must_use]
    pub fn drops(&self, over: Pascals, sea: PascalSeconds) -> f64 {
        60.0 * self.leaks(over, sea).value() / DROP
    }

    /// What it takes of the shaft's power, its surface going round at `by`.
    #[must_use]
    pub fn rubs(&self, by: MetersPerSecond) -> Watts {
        let [greased, dry] = RUBS;
        let mu = if self.dry { dry } else { greased };
        Watts::new(mu * self.stress() * PI * self.shaft.value() * self.long.value() * by.value().abs())
    }

    /// `dt` with the shaft's surface going round at `by`, the sea at `sea` and standing `over` it.
    pub fn step(&mut self, by: MetersPerSecond, (sea, over): (Kelvin, Pascals), thin: PascalSeconds, dt: Seconds) {
        let size = self.shaft.value() / 0.05;
        let away = COOLS * size + SEA * self.leaks(over, thin).value();
        let to = sea.value() + self.rubs(by).value() / away;
        self.own = to + (self.own - to) * det::exp(-away * dt.value() / (HOLDS * size));
        self.dry |= self.own > RUNS;
        self.worn += WEARS * self.stress() * by.value().abs() * dt.value();
        if self.own > CHARS {
            // What has charred wears the shaft: a groove of a tenth of a millimetre in a minute or so (an estimate).
            self.scored = det::min(self.scored + 1.5e-6 * dt.value(), 1e-4);
        }
    }

    /// How warm it is: a hand should bear it.
    #[must_use]
    pub fn own(&self) -> Kelvin {
        Kelvin::new(self.own).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// How deep it has scored its shaft.
    #[must_use]
    pub const fn scored(&self) -> Meters {
        Meters::new(self.scored)
    }

    /// How far its nut is round from slack.
    #[must_use]
    pub const fn turns(&self) -> f64 {
        self.turns
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SEA_AT: Kelvin = Kelvin::STANDARD_AMBIENT;
    const THIN: PascalSeconds = PascalSeconds::new(1.07e-3);
    /// Half a metre of sea over it.
    const OVER: Pascals = Pascals::new(5.03e3);
    /// 50 mm at 1,200 rpm.
    const BY: MetersPerSecond = MetersPerSecond::new(PI);

    /// A turn and a half: a gap of 150 e^(−2.25) = 15.8 µm passes `π 0.05 h³ 5,030 / (12 · 1.07e-3 · 0.032)` = 7.6e-9 m³/s, 9 drops a minute, and it runs some 30 K over the sea.
    /// Slack it lets in 23 L an hour.
    #[test]
    fn it_drips_as_it_should() {
        let mut gland = Gland::new(1.5, SEA_AT);
        assert!((gland.drops(OVER, THIN) - 9.1).abs() < 0.3, "{}", gland.drops(OVER, THIN));
        (0..3_600).for_each(|_| gland.step(BY, (SEA_AT, OVER), THIN, Seconds::new(1.0)));
        let warmer = gland.own().value() - SEA_AT.value();
        assert!((15.0..45.0).contains(&warmer) && !gland.dry, "{warmer}");
        let slack = Gland::new(0.0, SEA_AT).leaks(OVER, THIN).value() * 3.6e6;
        assert!((20.0..30.0).contains(&slack), "{slack}");
    }

    /// Nipped up to three and a half turns it is dry, its grease runs, it chars within minutes and scores the shaft: backed off it leaks many times what it did.
    #[test]
    fn nipped_dry_it_burns_and_scores_its_shaft() {
        let mut gland = Gland::new(3.5, SEA_AT);
        assert!(gland.drops(OVER, THIN) < 0.2);
        (0..1_800).for_each(|_| gland.step(BY, (SEA_AT, OVER), THIN, Seconds::new(1.0)));
        assert!(gland.scored().value() > 5e-5, "{:?}", gland);
        gland.pack(1.5);
        assert!(gland.drops(OVER, THIN) > 100.0);
    }
}
