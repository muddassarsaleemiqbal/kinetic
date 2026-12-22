//! Dirt in a circuit's oil, and what it does to a pump: how much there is, which cleanliness code that is, and how the gaps of a
//! pump open as it goes through (`damage-wear-wear-faults.md` §2.6).
//!
//! - **The code** counts particles over 4, 6 and 14 µm in a millilitre, each code twice the one under it (ISO 4406:2021). A count goes
//!   with a mass: Hydac's *Contamination handbook* puts 1 mg/L of fine test dust at code 17 (over 5 µm), 5 at 19, 20 at 21, 80 at 23,
//!   which is 800 particles over 6 µm(c) in a millilitre for each mg/L. The two other sizes are taken two codes over it and three under,
//!   as the usual codes stand (18/16/13 for a piston pump's circuit, 21/19/16 for new oil out of its drum, DIN 51524).
//! - **The pump.** Dirt grinds the faces its gears seal against, the harder the more pressure presses it into the gap, and a gap's leak
//!   goes as its cube. How much depends on what the dirt is. Both numbers are one test's (Karanović et al., *Applied Sciences* 13(13),
//!   7777, 2023, 6 cm³ gear pumps at 1,500 rpm and 100 bar with 30 L): 5 g of fresh test dust took one from 87 % to 11 % in 5.3 minutes,
//!   and oil that carried a pump's own fine wear at 22/21/19 took another from 83 % to 65 % in 624 hours. So sharp dust is thousands of
//!   times as harmful as the fines it is ground to on its way through a pump, half of it here at each pass (an **estimate**). By the
//!   second number a pump in oil at 18/16/13 leaks twice what it did after some 8,000 hours at 200 bar, about what such pumps are given.
//! - **Starved,** it pits: bubbles that it draws in fall shut against its faces. A pump running wholly on them is taken to double its gap
//!   in ten hours at its pressure (an **estimate**; makers say only "hours").

use kn_math::det;
use kn_units::{CubicMeters, Kilograms, KilogramsPerCubicMeter, Pascals, Seconds};

/// Particles over 6 µm(c) in a millilitre for each kg/m³ (g/L) of dust.
const COUNT: f64 = 800e3;
/// The dirt that opens a pump's gap by itself again at 100 bar, kg for each m³ it displaces in a turn: fresh dust, and fines.
const GRIND: [f64; 2] = [1_020.0, 4.1e6];
/// The share of fresh dust that a pass through a pump grinds to fines.
const BREAKS: f64 = 0.5;
const PRESSED: f64 = 1e7;
/// How long a pump running on bubbles alone takes to double its gap, s.
const PITS: f64 = 36_000.0;
/// The widest a gap grows, in new ones: past it nothing is left to seal.
const OPEN: f64 = 6.0;

/// The dirt that a tank's oil carries.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dirt {
    /// Sharp dust as it fell in, kg/m³.
    fresh: f64,
    /// Fines, kg/m³.
    fine: f64,
}

impl Dirt {
    /// New oil, as it comes: 21/19/16 (DIN 51524's limit).
    pub const NEW: Self = Self { fresh: 0.0, fine: 5e-3 };
    /// A machine's own, well filtered: 18/16/13.
    pub const CLEAN: Self = Self { fresh: 0.0, fine: 7e-4 };

    /// What of it there is in the oil.
    #[must_use]
    pub const fn held(&self) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(self.fresh + self.fine)
    }

    /// Fresh dust falls into `oil` and is stirred.
    pub fn stir(&mut self, dust: Kilograms, oil: CubicMeters) {
        self.fresh += det::max(dust.value(), 0.0) / det::max(oil.value(), 1e-6);
    }

    /// A filter takes `kept` out of `oil`, of both as they are.
    pub fn take(&mut self, kept: Kilograms, oil: CubicMeters) {
        let share = kept.value() / det::max(oil.value() * (self.fresh + self.fine), 1e-12);
        let left = 1.0 - det::clamp(share, 0.0, 1.0);
        self.fresh *= left;
        self.fine *= left;
    }

    /// A share `passed` of the oil goes through a pump, which grinds fresh dust fine.
    pub fn pass(&mut self, passed: f64) {
        let ground = self.fresh * det::clamp(BREAKS * passed, 0.0, 1.0);
        self.fresh -= ground;
        self.fine += ground;
    }

    /// Its ISO 4406 code: over 4, 6 and 14 µm(c).
    #[must_use]
    pub fn code(&self) -> [u8; 3] {
        let middle = COUNT * (self.fresh + self.fine);
        [4.0, 1.0, 0.125].map(|share| scale(share * middle))
    }
}

/// The scale number of `count` particles in a millilitre: 0.01 is 0, and each next one twice as many.
fn scale(count: f64) -> u8 {
    let (mut code, mut top) = (0, 0.01);
    while top < count && code < 30 {
        top *= 2.0;
        code += 1;
    }
    code
}

/// ISO 281:2007's contamination factor e_C for a bearing of mean diameter `mean` mm in circulating oil that is filtered to `code`, its
/// film's viscosity ratio `kappa` (annex A.4, figures A.1 to A.4: the constants for β6 = 200 to β40 = 75, whose codes are -/13/10,
/// -/15/12, -/17/14 and -/19/16; dirtier than that it is A.8's for heavy contamination).
#[must_use]
pub fn bearing_factor(code: [u8; 3], kappa: f64, mean: f64) -> f64 {
    let [_, middle, _] = code;
    let (first, second) = match middle {
        0..=13 => (0.0864, 0.6796),
        14..=15 => (0.0432, 1.141),
        16..=17 => (0.0288, 1.670),
        18..=19 => (0.0216, 2.5164),
        _ => return 0.0,
    };
    let mean = det::max(mean, 1.0);
    let film = det::min(first * det::pow(det::max(kappa, 0.0), 0.68) * det::pow(mean, 0.55), 1.0);
    det::max(film * (1.0 - second / det::pow(mean, 1.0 / 3.0)), 0.0)
}

/// How far a pump's gaps have opened.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PumpWear {
    /// What it displaces in a turn, m³.
    turn: f64,
    /// The gap gained, in new ones.
    opened: f64,
}

impl PumpWear {
    /// A new pump that displaces `turn` in a turn.
    #[must_use]
    pub const fn new(turn: CubicMeters) -> Self {
        Self { turn: turn.value(), opened: 0.0 }
    }

    /// `oil` goes through it with `dirt` in it while it holds `pressure`.
    pub fn grind(&mut self, dirt: &Dirt, oil: CubicMeters, pressure: Pascals) {
        let pressed = det::max(pressure.value(), 0.0) / PRESSED;
        let harm = dirt.fresh / GRIND[0] + dirt.fine / GRIND[1];
        self.widen(harm * oil.value().abs() / det::max(self.turn, 1e-9) * pressed);
    }

    /// It runs for `time` at `pressure` with a share `bubbles` of what it draws in gas.
    pub fn pit(&mut self, bubbles: f64, pressure: Pascals, time: Seconds) {
        let pressed = det::max(pressure.value(), 0.0) / PRESSED;
        self.widen(det::clamp(bubbles, 0.0, 1.0) * pressed * det::max(time.value(), 0.0) / PITS);
    }

    fn widen(&mut self, by: f64) {
        self.opened = det::min(self.opened + by, OPEN - 1.0);
    }

    /// Its gap, in new ones.
    #[must_use]
    pub fn gap(&self) -> f64 {
        1.0 + self.opened
    }

    /// Its leak, in a new one's: a gap passes as its cube.
    #[must_use]
    pub fn leak(&self) -> f64 {
        let gap = self.gap();
        gap * gap * gap
    }

    /// Fits a new pump.
    pub fn renew(&mut self) {
        self.opened = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Hydac's table: mg/L against the code over 5 µm.
    #[test]
    fn a_mass_of_dust_has_its_code() {
        for (mg, code) in [(0.1, 13), (0.5, 16), (1.0, 17), (5.0, 19), (20.0, 21), (40.0, 22), (80.0, 23)] {
            let d = Dirt { fresh: 0.0, fine: 1e-3 * mg };
            assert_eq!(d.code()[1], code, "{mg} mg/L is {:?}", d.code());
        }
        assert_eq!((Dirt::NEW.code(), Dirt::CLEAN.code()), ([21, 19, 16], [18, 16, 13]));
    }

    /// Hours at `litres` a minute and `bar` until a pump of `turn` cm³ leaks `times` as much, in a tank of fines.
    fn hours(dirt: Dirt, turn: f64, litres: f64, bar: f64, times: f64) -> f64 {
        let mut p = PumpWear::new(CubicMeters::new(1e-6 * turn));
        let mut hours = 0.0;
        while p.leak() < times {
            p.grind(&dirt, CubicMeters::new(60e-3 * litres), Pascals::from_bar(bar));
            hours += 1.0;
        }
        hours
    }

    /// The test's own pumps, and the life that its numbers give one in clean oil.
    #[test]
    fn dirt_opens_a_pump_as_it_was_measured() {
        let (oil, second) = (CubicMeters::new(0.030), CubicMeters::new(9e-3 / 60.0));
        let mut dirt = Dirt::CLEAN;
        dirt.stir(Kilograms::new(5e-3), oil);
        let mut p = PumpWear::new(CubicMeters::new(6e-6));
        for _ in 0..318 {
            p.grind(&dirt, second, Pascals::from_bar(100.0));
            dirt.pass(second.value() / oil.value());
        }
        let efficiency = 1.0 - 0.13 * p.leak();
        assert!((efficiency - 0.11).abs() < 0.05, "{efficiency}");
        // 22/21/19 is some 20 mg/L; 0.83 to 0.65.
        let worn = hours(Dirt { fresh: 0.0, fine: 0.020 }, 6.0, 9.0, 100.0, 0.35 / 0.17);
        assert!((worn - 624.0).abs() < 60.0, "{worn} h");
        let life = hours(Dirt::CLEAN, 27.0, 40.0, 200.0, 2.0);
        assert!((5_000.0..12_000.0).contains(&life), "{life} h");
    }

    /// ISO 281's own trend: a 100 mm bearing's factor falls as its oil gets dirtier.
    #[test]
    fn dirtier_oil_costs_a_bearing() {
        let at = |c: u8| bearing_factor([c + 2, c, c - 3], 1.0, 100.0);
        let [a, b, c, d, e] = [13, 15, 17, 19, 21].map(at);
        assert!(a > b && b > c && c > d && d > e && e < 1e-9, "{a} {b} {c} {d} {e}");
        assert!((0.8..=1.0).contains(&a) && (0.1..0.25).contains(&d), "{a} {d}");
    }
}
