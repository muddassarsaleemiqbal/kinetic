//! A filling station's automatic nozzle in a machine's filler neck (`docs/catalogue/tools.md`, `fuel_nozzle`): what
//! it pours, when it shuts itself off, and what it spills.
//!
//! A nozzle's venturi draws air down a tube to a port at the tip of its spout. While that port is open the air it
//! draws keeps the diaphragm's chamber near the air outside; the moment liquid covers the port the chamber's vacuum
//! deepens and the latch drops the trigger. That is how a nozzle knows a tank is full, and it is also why a nozzle
//! shuts off early on some machines: the liquid that covers the port need not be the tank's, but the column standing
//! in a filler neck too narrow to swallow what the nozzle pours.
//!
//! So the neck is the whole of it. What it can swallow is a short pipe's flow under the head standing in it
//! (`Cd · A · √(2gh)`, the orifice law with a sharp-edged coefficient). A nozzle that pours less than that keeps the
//! neck empty and runs until the tank's own liquid reaches the port, which is a full tank; one that pours more backs
//! the neck up until the column reaches the port, which is not. Holding the trigger open past the shut-off (a lever
//! held by hand, or a catch left in) fills the neck to its mouth, and the rest runs down the machine.
//!
//! Spouts are sized so that a nozzle only enters a mouth made for its fuel ([`Nozzle::fits`]). The sizes here are the
//! ones the catalogue names for ISO 9158 petrol, ISO 9159 diesel and ISO 22241 urea spouts, as **estimates**: they
//! are the diameters those standards are commonly quoted for, not ones read off the standards themselves.

use kn_units::{CubicMeters, CubicMetersPerSecond, Meters, Seconds, SquareMeters};

/// Gravity, m/s².
const G: f64 = 9.806_65;
/// A sharp-edged entry's discharge coefficient, which is what a filler neck's mouth is.
const CD: f64 = 0.62;
/// How long the port has to stay covered before the latch drops, s, and how many times faster it dries (estimates:
/// a nozzle shuts off in a moment, and does not re-arm itself while the fuel runs back down).
const LATCH: (f64, f64) = (0.12, 2.0);

/// How a nozzle is built.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NozzleSpec {
    /// What it pours with the trigger held wide, m³/s.
    pub flow: CubicMetersPerSecond,
    /// Its spout's diameter.
    pub spout: Meters,
    /// How far above the neck's foot its sensing port sits when the spout is in as far as it goes.
    pub port: Meters,
}

/// A machine's filler neck: the mouth a spout has to pass, the neck's bore and how far it stands above the tank.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Neck {
    /// The widest spout its mouth takes.
    pub mouth: Meters,
    /// The neck's own cross-section.
    pub bore: SquareMeters,
    /// How far the neck's foot stands above the tank's liquid when the tank is full.
    pub rise: Meters,
}

/// What a step of pouring did.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pouring {
    /// What went into the tank, m³/s.
    pub into: CubicMetersPerSecond,
    /// What came back out of the mouth and down the machine, m³/s.
    pub spilled: CubicMetersPerSecond,
}

/// A nozzle in a neck.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Nozzle {
    /// How it is built.
    pub spec: NozzleSpec,
    held: f64,
    standing: f64,
    wet: f64,
    tripped: bool,
    spilled: f64,
}

impl NozzleSpec {
    /// A filling station's petrol nozzle: 40 L/min through a 21 mm spout.
    #[must_use]
    pub fn petrol() -> Self {
        Self::new(40.0, 0.021)
    }

    /// A filling station's diesel nozzle: 60 L/min through a 25 mm spout.
    #[must_use]
    pub fn diesel() -> Self {
        Self::new(60.0, 0.025)
    }

    /// A truck lane's high-flow diesel nozzle: 130 L/min through a 38 mm spout.
    #[must_use]
    pub fn high_flow() -> Self {
        Self::new(130.0, 0.038)
    }

    /// A urea nozzle for a machine's exhaust fluid: 10 L/min through a 19 mm spout.
    #[must_use]
    pub fn urea() -> Self {
        Self::new(10.0, 0.019)
    }

    /// One pouring `litres` a minute through a spout `spout` m across, its port a spout's width above the foot.
    fn new(litres: f64, spout: f64) -> Self {
        Self { flow: CubicMetersPerSecond::new(litres / 60_000.0), spout: Meters::new(spout), port: Meters::new(spout) }
    }
}

impl Nozzle {
    /// One hung up, its trigger free.
    #[must_use]
    pub const fn new(spec: NozzleSpec) -> Self {
        Self { spec, held: 0.0, standing: 0.0, wet: 0.0, tripped: false, spilled: 0.0 }
    }

    /// Whether its spout passes `neck`'s mouth: a diesel spout does not enter a petrol neck.
    #[must_use]
    pub fn fits(&self, neck: &Neck) -> bool {
        self.spec.spout.value() <= neck.mouth.value()
    }

    /// Holds the trigger `held` of the way back, 0 to 1. A latch that has dropped takes no more until it is reset.
    pub fn squeeze(&mut self, held: f64) {
        if !self.tripped {
            self.held = held.clamp(0.0, 1.0);
        }
    }

    /// Holds it open past the shut-off, the way a lever held by hand does.
    pub fn hold_open(&mut self, held: f64) {
        self.held = held.clamp(0.0, 1.0);
    }

    /// Lets the trigger go and arms the latch again.
    pub fn reset(&mut self) {
        self.held = 0.0;
        self.tripped = false;
        self.wet = 0.0;
    }

    /// Whether its latch has dropped.
    #[must_use]
    pub const fn tripped(&self) -> bool {
        self.tripped
    }

    /// How far the liquid stands in the neck.
    #[must_use]
    pub const fn standing(&self) -> Meters {
        Meters::new(self.standing)
    }

    /// What it has spilled since it was made.
    #[must_use]
    pub const fn spilled(&self) -> CubicMeters {
        CubicMeters::new(self.spilled)
    }

    /// Pours for `dt` into `neck`, whose tank's liquid stands `below` the neck's foot (negative where it has risen
    /// into the neck). Gives what went into the tank and what came back out of the mouth.
    pub fn pour(&mut self, neck: &Neck, below: Meters, dt: Seconds) -> Pouring {
        let (h, bore) = (dt.value().max(1e-9), neck.bore.value().max(1e-9));
        let rise = neck.rise.value().max(0.0);
        // Where the tank's own liquid has risen into the neck, the column in the neck is at least that deep.
        let risen = (-below.value()).clamp(0.0, rise);
        self.standing = self.standing.max(risen);
        let poured = self.held * self.spec.flow.value();
        // What drives the neck's flow: the column standing above the tank's level, and the drop to a tank whose
        // liquid has not reached the foot.
        let head = (self.standing - risen) + if below.value() > 0.0 { rise.min(below.value()) } else { 0.0 };
        let swallows = CD * bore * kn_math::det::sqrt(2.0 * G * head.max(0.0));
        let have = poured + (self.standing - risen) * bore / h;
        let into = swallows.min(have.max(0.0));
        let left = self.standing + (poured - into) * h / bore;
        self.standing = left.clamp(risen, rise);
        let spilled = if left > rise { (left - rise) * bore / h } else { 0.0 };
        self.spilled += spilled * h;
        self.wet(h, neck);
        Pouring { into: CubicMetersPerSecond::new(into), spilled: CubicMetersPerSecond::new(spilled) }
    }

    /// Wets or dries the sensing port, and drops the latch once it has been covered long enough.
    fn wet(&mut self, h: f64, neck: &Neck) {
        let covered = self.standing >= self.spec.port.value().min(neck.rise.value());
        self.wet = if covered { self.wet + h } else { (self.wet - LATCH.1 * h).max(0.0) };
        if self.wet >= LATCH.0 {
            self.tripped = true;
            self.held = 0.0;
        }
    }
}

#[cfg(test)]
mod tests;
