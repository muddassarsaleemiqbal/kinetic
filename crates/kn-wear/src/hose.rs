//! Hoses and their elastomer: heat ageing, pressure-impulse fatigue, a weep at the crimp and a burst
//! (`damage-wear-wear-faults.md` §2.5).
//!
//! SAE J517 rates a hydraulic hose's minimum burst at four times its working pressure, and ISO 6803 tests its
//! impulse life at 133 % of working pressure (200,000 cycles for two-wire braid, 500,000 for four-spiral). Each
//! spike above 85 % of working pressure spends 1 / N(p) of that life, N(p) = N_imp (1.33 p_w / p)^5, a Basquin
//! line through the rated point. Heat ages the elastomer on the Arrhenius clock that insulation uses: 10,000 h at the
//! compound's temperature limit, halving every 10 K. The worse of the two lowers the burst pressure from 4 p_w
//! toward p_w. Past 80 % elastomer age the crimp weeps; above its burst pressure the hose splits, a hole half the
//! bore. The fluid network turns either into a real orifice.

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Pascals, Seconds, SquareMeters};

use crate::ageing;

/// The impulse test pressure as a share of working pressure (ISO 6803).
const TEST: f64 = 1.33;

/// Spikes below this share of working pressure spend no impulse life.
pub const GATE: f64 = 0.85;

/// The Basquin exponent of the impulse line.
const SLOPE: f64 = 5.0;

/// The elastomer age past which the crimp weeps.
const WEEPS: f64 = 0.8;

/// A hose elastomer and its temperature limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Elastomer {
    /// Nitrile (NBR), to 100 °C.
    Nitrile,
    /// EPDM, to 125 °C.
    Epdm,
    /// Fluoroelastomer (FKM), to 200 °C.
    Fluoro,
    /// Silicone, to 220 °C.
    Silicone,
}

impl Elastomer {
    /// The temperature limit.
    #[must_use]
    pub fn limit(self) -> Kelvin {
        let celsius = match self {
            Self::Nitrile => 100.0,
            Self::Epdm => 125.0,
            Self::Fluoro => 200.0,
            Self::Silicone => 220.0,
        };
        Kelvin::from_celsius(celsius).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }
}

/// A hydraulic or coolant hose.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hose {
    /// The rated working pressure.
    pub working: Pascals,
    /// The bore's area.
    pub bore: SquareMeters,
    /// The impulse cycles rated at 133 % of working pressure.
    pub impulses: f64,
    /// The elastomer.
    pub elastomer: Elastomer,
    /// The crimp weep's area once it opens.
    pub weep: SquareMeters,
    /// The elastomer age, from 0 (new) to 1.
    age: f64,
    /// The impulse life spent.
    fatigue: f64,
    /// Whether it has burst.
    burst: bool,
}

impl Hose {
    /// A two-wire braided hose (SAE 100R2 / EN 853 2SN): 200,000 impulses, nitrile, a 0.05 mm² weep.
    #[must_use]
    pub const fn braided(working: Pascals, bore: SquareMeters) -> Self {
        Self::new(working, bore, 2e5)
    }

    /// A four-spiral hose (EN 856 4SH): 500,000 impulses.
    #[must_use]
    pub const fn spiral(working: Pascals, bore: SquareMeters) -> Self {
        Self::new(working, bore, 5e5)
    }

    const fn new(working: Pascals, bore: SquareMeters, impulses: f64) -> Self {
        Self {
            working,
            bore,
            impulses,
            elastomer: Elastomer::Nitrile,
            weep: SquareMeters::new(0.05e-6),
            age: 0.0,
            fatigue: 0.0,
            burst: false,
        }
    }

    /// Ages the elastomer for `step` at this temperature.
    pub fn heat(&mut self, step: Seconds, temperature: Kelvin) {
        let rated = Seconds::new(10_000.0 * 3600.0);
        let life = ageing::life(rated, self.elastomer.limit(), DeltaKelvin::new(10.0), temperature);
        self.age = (self.age + step.value().max(0.0) / life.value()).min(1.0);
    }

    /// The impulse cycles to failure at a spike of this peak pressure; infinite below the gate.
    #[must_use]
    pub fn cycles_at(&self, peak: Pascals) -> f64 {
        let share = peak.value() / self.working.value().max(1.0);
        if share < GATE { f64::INFINITY } else { self.impulses * det::pow(TEST / share, SLOPE) }
    }

    /// Takes a line pressure: a spike above the gate spends impulse life, and a pressure above the residual burst
    /// pressure splits the hose. Gives whether it burst now.
    pub fn pressure(&mut self, peak: Pascals) -> bool {
        self.fatigue = (self.fatigue + 1.0 / self.cycles_at(peak)).min(1.0);
        self.check(peak)
    }

    /// Takes a line pressure without counting it as a spike: above the residual burst pressure the hose splits.
    /// Gives whether it burst now.
    pub fn check(&mut self, line: Pascals) -> bool {
        let now = !self.burst && line.value() > self.burst_pressure().value();
        self.burst |= now;
        now
    }

    /// The pressure it bursts at now: 4 p_w new, falling to p_w as age or impulse fatigue reaches its end.
    #[must_use]
    pub fn burst_pressure(&self) -> Pascals {
        Pascals::new(self.working.value() * (4.0 - 3.0 * self.age.max(self.fatigue)))
    }

    /// The elastomer age.
    #[must_use]
    pub const fn age(&self) -> f64 {
        self.age
    }

    /// The impulse life spent.
    #[must_use]
    pub const fn fatigue(&self) -> f64 {
        self.fatigue
    }

    /// Whether it has burst.
    #[must_use]
    pub const fn burst(&self) -> bool {
        self.burst
    }

    /// The hole to atmosphere: none, a weep at the aged crimp, or half the bore once burst.
    #[must_use]
    pub fn leak(&self) -> SquareMeters {
        if self.burst {
            SquareMeters::new(0.5 * self.bore.value())
        } else if self.age >= WEEPS {
            self.weep
        } else {
            SquareMeters::new(0.0)
        }
    }
}
