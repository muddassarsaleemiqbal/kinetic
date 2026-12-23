//! A grey iron brake disc (`damage-wear-wear-faults.md` §2.2, item 3): worn by its pads, and cracked and warped by water on
//! it while it is hot.
//!
//! Water thrown on a hot disc cools its skin while its core holds it stretched, `σ = ψ E α ΔT / (1 − ν)`, where `1 / ψ =
//! 1.5 + 3.25 / Bi − 0.5 e^(−16 / Bi)` is the share of a plate's shock that gets to its skin at the Biot number `h (t / 2) /
//! k` (Manson, *Behavior of materials under conditions of thermal stress*, NACA TN 2933, 1953). Past the iron's tensile
//! strength the skin cracks, and what it strained beyond stays in it: the wet place stands proud of the rest by that share
//! of the disc's thickness (this crate's estimate), a disc thickness variation once round. A 22 mm disc stands it from 500
//! degrees and not from much more.
//!
//! **Left out in the rain** its bare iron flash-rusts, a film that grows as `15 µm (1 − e^(−t / 12 h))` while it is wet (this crate's
//! estimate from discs brown after a night), and the pads scrape it off in the next few stops, gripping a little harder on it while
//! it lasts.

use kn_math::det;
use kn_units::{CubicMeters, Joules, JoulesPerKelvin, Kelvin, Meters, Seconds, SquareMeters};

/// EN-GJL-250: Young's modulus, Pa, expansion, 1/K, Poisson's ratio, tensile strength, Pa, conductivity hot, W/(m·K), and
/// The most of its thickness that wears away.
const GONE: f64 = 0.95;
/// heat held, J/(m³·K).
const MODULUS: f64 = 110e9;
const EXPANSION: f64 = 11.7e-6;
const POISSON: f64 = 0.26;
const STRENGTH: f64 = 250e6;
const CONDUCTION: f64 = 45.0;
const HOLDS: f64 = 7200.0 * 500.0;
/// Water boiling off a hot face, W/(m²·K), and what it holds the face at, K (nucleate boiling; Incropera and DeWitt).
const BOILING: f64 = 1e4;
const BOILS_AT: f64 = 373.15;

/// The most a wet disc's flash rust comes to, m, how long it takes, s, and what it adds to the pads' grip at that.
const RUST: f64 = 15e-6;
const RUSTS_IN: f64 = 12.0 * 3600.0;
const GRABS: f64 = 0.15;
/// The work that scrapes a square metre of it a metre deep, J/m³: 15 µm off both faces of a car's disc in two or three easy stops
/// of 50 kJ a wheel.
const SCRAPED: f64 = 1.2e11;

/// A brake disc.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Disc {
    /// Its thickness when new, and the least it may wear to.
    pub new: Meters,
    /// See `new`.
    pub least: Meters,
    /// The ring its pads sweep, one face's.
    pub swept: SquareMeters,
    /// How much its thickness has worn, m.
    worn: f64,
    /// How much its thickness varies round it, thickest over thinnest, m.
    warp: f64,
    cracked: bool,
    /// The flash rust on its faces, m.
    #[serde(default)]
    rust: f64,
}

impl Disc {
    /// A new disc of thickness `new`, fit to wear to `least`, its pads sweeping `swept` of each face.
    #[must_use]
    pub const fn new(new: Meters, least: Meters, swept: SquareMeters) -> Self {
        Self { new, least, swept, worn: 0.0, warp: 0.0, cracked: false, rust: 0.0 }
    }

    /// Its mean thickness now.
    #[must_use]
    pub fn thickness(&self) -> Meters {
        Meters::new(det::max(self.new.value() - self.worn, 0.0))
    }

    /// Whether it is worn past its least thickness.
    #[must_use]
    pub fn is_worn_out(&self) -> bool {
        self.thickness().value() < self.least.value()
    }

    /// Whether water has cracked it.
    #[must_use]
    pub const fn is_cracked(&self) -> bool {
        self.cracked
    }

    /// How much its thickness varies round it, thickest over thinnest.
    #[must_use]
    pub const fn warp(&self) -> Meters {
        Meters::new(self.warp)
    }

    /// The heat its swept ring holds a kelvin: less the thinner it is worn, so that it runs hotter.
    #[must_use]
    pub fn holds(&self) -> JoulesPerKelvin {
        JoulesPerKelvin::new(HOLDS * self.swept.value() * self.thickness().value())
    }

    /// Wears both its faces by `share` of the lining its pads lost, down to the twentieth of it that nothing is left to rub on past.
    pub fn wear(&mut self, lining: CubicMeters, share: f64) {
        self.worn = det::min(self.worn + share * lining.value() / self.swept.value(), GONE * self.new.value());
    }

    /// Stands wet for `time`.
    pub fn stand_wet(&mut self, time: Seconds) {
        self.rust = RUST + (self.rust - RUST) * det::exp(-time.value().max(0.0) / RUSTS_IN);
    }

    /// Scrapes its faces with `energy` of braking.
    pub fn scrape(&mut self, energy: Joules) {
        self.rust = det::max(self.rust - energy.value().abs() / (SCRAPED * 2.0 * self.swept.value()), 0.0);
    }

    /// The flash rust on it.
    #[must_use]
    pub const fn rust(&self) -> Meters {
        Meters::new(self.rust)
    }

    /// How many times their grip on clean iron its pads have on it.
    #[must_use]
    pub fn grabs(&self) -> f64 {
        1.0 + GRABS * self.rust / RUST
    }

    /// The tension water on it puts in its skin at `temperature`, Pa.
    #[must_use]
    pub fn shock(&self, temperature: Kelvin) -> f64 {
        let hotter = det::max(temperature.value() - BOILS_AT, 0.0);
        let biot = BOILING * 0.5 * self.thickness().value() / CONDUCTION;
        if biot <= 0.0 {
            return 0.0;
        }
        let share = 1.0 / (1.5 + 3.25 / biot - 0.5 * det::exp(-16.0 / biot));
        det::min(share, 1.0) * MODULUS * EXPANSION * hotter / (1.0 - POISSON)
    }

    /// Water thrown on it at `temperature`; returns whether it cracked now.
    pub fn splash(&mut self, temperature: Kelvin) -> bool {
        let past = self.shock(temperature) - STRENGTH;
        if past <= 0.0 {
            return false;
        }
        // The same place takes the same strain again, so only a harder shock warps it more.
        self.warp = det::max(self.warp, past / MODULUS * self.thickness().value());
        !core::mem::replace(&mut self.cracked, true)
    }

    /// Turned true and to the least of its thickness round it, its cracks still in it: a disc skimmed on a lathe.
    pub fn skim(&mut self) {
        self.worn += self.warp;
        self.warp = 0.0;
    }
}
