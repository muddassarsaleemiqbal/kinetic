//! The rotary lip seal on a turning shaft (`docs/catalogue/joints.md`, seal lips; `damage-wear-wear-faults.md`
//! §2.5): the garter-sprung ring that keeps the oil in a gearbox or the air out of a two-stroke's crankcase.
//!
//! Its lip is pressed on the shaft by its own interference and a garter spring, some 0.15 N for every millimetre of
//! the shaft's circumference. Turning, it rubs: `τ = μ F r`, which on a 50 mm shaft is about 0.06 N·m, and 19 W at
//! 3,000 rev/min. All of that goes under the lip, where there is little to carry it away, so the lip runs tens of
//! degrees above the oil it seals: some 30 K for that seal, which is what makers allow for.
//!
//! A nitrile lip is good to about 100 °C. Past that it hardens: the rubber cross-links, loses its spring and stops
//! following the shaft, and the seal begins to pass. So do the hours: hardening goes on slowly at any temperature
//! and quickly above its limit. The shaft wears its own groove under the lip, and once the groove is deeper than
//! what is left of the lip's follow-up, the seal passes whatever its condition.
//!
//! Passing means oil out of a gearbox, and on a two-stroke's crankcase it means air in: the engine then runs lean,
//! and that is the commonest way a chainsaw is killed.

use kn_units::{Kelvin, Meters, NewtonMeters, Newtons, RadiansPerSecond, Seconds, Watts};

/// What a lip presses with for every metre of the shaft's circumference, N/m (makers' radial loads for small seals).
const PRESSES: f64 = 150.0;
/// The lip's friction on a wet shaft, and how much of its load is left when it has hardened right through.
const RUBS: f64 = 0.10;
const HARD: f64 = 0.25;
/// What the lip's heat has to pass through to the oil and the housing, W/K per metre of circumference.
const CARRIES: f64 = 4.0;
/// How long a nitrile lip takes to harden right through with its lip at its limit, s (some 8,000 h, the life
/// makers give such a seal), and how much faster that goes for every ten degrees over it (rubber's own rule of
/// thumb: ageing doubles every 10 K).
const LASTS: f64 = 3.0e7;
const DOUBLES: f64 = 10.0;
/// How deep a groove the shaft wears under the lip, m for every metre it slides, dirty or clean.
const GROOVES: (f64, f64) = (1.0e-13, 6.0e-11);

/// A lip seal's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LipSpec {
    /// The shaft it runs on.
    pub shaft: Meters,
    /// How far the lip can follow the shaft before it is off it: its own squeeze.
    pub follow: Meters,
    /// The temperature its rubber is good to, °C.
    pub limit: f64,
}

impl LipSpec {
    /// A 50 mm nitrile crankshaft seal, good to 100 °C, following 0.25 mm.
    pub const SHAFT_50: Self = Self { shaft: Meters::new(0.050), follow: Meters::new(0.25e-3), limit: 100.0 };

    /// A chainsaw's 15 mm crankcase seal, the one whose failure runs the engine lean.
    pub const CRANKCASE_15: Self = Self { shaft: Meters::new(0.015), follow: Meters::new(0.15e-3), limit: 100.0 };

    /// What the lip presses the shaft with, N.
    #[must_use]
    pub fn load(&self) -> Newtons {
        Newtons::new(PRESSES * core::f64::consts::PI * self.shaft.value())
    }
}

/// What a lip seal is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lipped {
    /// What it costs to turn the shaft, N·m, and what that makes as heat.
    pub torque: f64,
    /// See above.
    pub watts: f64,
    /// How hot the lip itself runs, °C.
    pub lip: f64,
    /// How far it has hardened, 0 new and 1 right through.
    pub hardened: f64,
    /// How deep a groove the shaft has worn, m.
    pub groove: f64,
    /// Whether it passes now.
    pub passing: bool,
}

/// A lip seal.
#[derive(Clone, Debug)]
pub struct LipSeal {
    spec: LipSpec,
    hardened: f64,
    groove: f64,
    /// How much faster the shaft grooves than it would clean: 1 clean, tens in dirt.
    dirt: f64,
    reading: Lipped,
}

impl LipSeal {
    /// A new seal of `spec`, on a clean shaft.
    #[must_use]
    pub fn new(spec: LipSpec) -> Self {
        Self { spec, hardened: 0.0, groove: 0.0, dirt: 0.0, reading: Lipped::default() }
    }

    /// Runs it in dirt: `grit` 0 for a clean shaft, 1 for an open shaft in a dusty place.
    pub fn dirt(&mut self, grit: f64) {
        self.dirt = grit.clamp(0.0, 1.0);
    }

    /// Hardens it by hand, as years in service would: `share` 0 new, 1 hardened right through.
    pub fn harden(&mut self, share: f64) {
        self.hardened = share.clamp(0.0, 1.0);
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> Lipped {
        self.reading
    }

    /// Whether it passes: hardened past what the shaft's own groove leaves it.
    #[must_use]
    pub fn passing(&self) -> bool {
        let left = self.spec.follow.value() * (1.0 - self.hardened);
        self.hardened > 0.8 || self.groove > left
    }

    /// Turns the shaft at `omega` in oil at `oil` for `dt`, and gives what it costs.
    pub fn turn(&mut self, omega: RadiansPerSecond, oil: Kelvin, dt: Seconds) -> NewtonMeters {
        let (w, h) = (omega.value().abs(), dt.value().max(0.0));
        let radius = 0.5 * self.spec.shaft.value();
        let load = self.spec.load().value() * (1.0 - (1.0 - HARD) * self.hardened);
        let torque = RUBS * load * radius;
        let watts = torque * w;
        // The lip's own temperature: its heat over what the shaft and the housing carry away.
        let carries = CARRIES * core::f64::consts::PI * self.spec.shaft.value();
        let lip = oil.to_celsius() + watts / carries.max(1e-9);
        // Hardening: its own rule of thumb, twice as fast for every ten degrees over the rubber's limit.
        let over = lip - self.spec.limit;
        let rate = kn_math::det::pow(2.0, over / DOUBLES) / LASTS;
        self.hardened = (self.hardened + rate * h).min(1.0);
        // The shaft's groove under it.
        let (clean, gritty) = GROOVES;
        let slide = w * radius * h;
        self.groove += (clean + (gritty - clean) * self.dirt) * slide;
        self.reading =
            Lipped { torque, watts, lip, hardened: self.hardened, groove: self.groove, passing: self.passing() };
        NewtonMeters::new(torque)
    }

    /// What it costs to turn, as power.
    #[must_use]
    pub const fn loss(&self) -> Watts {
        Watts::new(self.reading.watts)
    }
}

#[cfg(test)]
mod tests;
