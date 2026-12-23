//! A heated windscreen (`damage-wear-impacts.md` §5): fine wires from top to bottom between its two sheets of glass, side by side on two bars,
//! fed by the vehicle's battery. It clears the frost of a night in a few minutes, and a crack across it cuts the wires it crosses: they are
//! dead from top to bottom, and that strip stays white.
//!
//! - **Heat:** every strip is a resistor of its own across the bars, `V² / R` over its glass; all of them hang on one lead, so the fewer are
//!   left, the harder the battery drives each: `V = E / (1 + r Σ 1/R)`.
//! - **A crack** of a laminated pane covers as much of its width as its web covers of its area ([`kn_impact::Pane::Cracked`]), about where it was
//!   struck, and takes from each strip the share of its wires that it crosses.
//! - A relay lets go after some minutes, for its 75 A would flatten a battery in an hour.

use kn_impact::{Glazing, Kind, Pane};
use kn_units::{Amps, Kelvin, KilogramsPerSquareMeter, Radians, Seconds, Volts, Watts, WattsPerSquareMeter};

use crate::screen::{Meets, Screen};

/// How many strips it is taken in.
pub const STRIPS: usize = 8;
const PARTS: f64 = 8.0;
/// Its glass, m², and what it draws whole at twelve volts, A (a car's; the makers give 60 to 80 A), with its lead's resistance, Ω, and how long its
/// relay holds, s (**estimates**).
const GLASS: f64 = 1.2;
const DRAWS: f64 = 75.0;
const LEAD: f64 = 0.012;
const HOLDS: f64 = 360.0;
/// The blows that crack a sheet of its glass and tear it through, J (`damage-wear-impacts.md` §5).
const BLOWS: Kind = Kind::Laminated { crack: 5.0, tear: 250.0 };

/// A heated windscreen.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Heated {
    /// The glass, strip by strip from one side.
    strips: Vec<Screen>,
    /// The share of each strip's wires that are whole.
    whole: [f64; STRIPS],
    /// Its glass as it breaks.
    pub pane: Glazing,
    /// How long its relay still holds, s.
    left: f64,
    /// What it draws now, and has drawn since it was new, C.
    amps: f64,
    drawn: f64,
}

impl Heated {
    /// A whole one, `tilt` from level, all of it at `start`, off.
    #[must_use]
    pub fn new(tilt: Radians, start: Kelvin) -> Self {
        Self {
            strips: vec![Screen::new(tilt, start); STRIPS],
            whole: [1.0; STRIPS],
            pane: Glazing::new(BLOWS),
            left: 0.0,
            amps: 0.0,
            drawn: 0.0,
        }
    }

    /// Someone presses its switch: it heats until its relay lets go, or stops.
    pub fn press(&mut self) {
        self.left = if self.left > 0.0 { 0.0 } else { HOLDS };
    }

    /// Something strikes it with `energy`, J, `at` across it, 0 to 1.
    pub fn strike(&mut self, energy: f64, at: f64) {
        self.pane.strike(energy);
        let wide = match self.pane.pane {
            Pane::Cracked { density } => density,
            Pane::Torn { .. } | Pane::Diced => 1.0,
            Pane::Intact | Pane::Bowed { .. } => 0.0,
        };
        let (from, to) = (at - 0.5 * wide, at + 0.5 * wide);
        for (k, share) in (0_u8..).zip(&mut self.whole) {
            let (a, b) = (f64::from(k) / PARTS, f64::from(k + 1) / PARTS);
            let crossed = ((to.min(b) - from.max(a)) * PARTS).clamp(0.0, 1.0);
            *share = share.min(1.0 - crossed);
        }
    }

    /// The voltage across its bars, V, and what all of it draws with `battery` behind it.
    #[must_use]
    pub fn draws(&self, battery: Volts) -> (Volts, Amps) {
        if self.left <= 0.0 {
            return (Volts::new(0.0), Amps::new(0.0));
        }
        let conducts = self.whole.iter().sum::<f64>() / PARTS * DRAWS / 12.0;
        let across = battery.value() / (1.0 + LEAD * conducts);
        (Volts::new(across), Amps::new(across * conducts))
    }

    /// `dt` in the weather it `meets`, the cab's air at `cab` behind it and `battery` feeding it.
    pub fn step(&mut self, meets: &Meets, (cab, battery): (Kelvin, Volts), dt: Seconds) {
        // The relay lets go within a stretch: the two parts of it one after the other.
        let mut rest = dt.value();
        while rest > 1e-9 {
            let step = if self.left > 0.0 { rest.min(self.left).min(1.0) } else { rest };
            let (across, amps) = self.draws(battery);
            // What a whole strip gives, over its glass.
            let heat = across.value() * across.value() * DRAWS / 12.0 / GLASS;
            for (strip, whole) in self.strips.iter_mut().zip(self.whole) {
                strip.set_cab_heated(cab, false, WattsPerSquareMeter::new(heat * whole));
                strip.step(meets, Seconds::new(step));
            }
            self.amps = amps.value();
            self.drawn += self.amps * step;
            self.left = (self.left - step).max(0.0);
            rest -= step;
        }
    }

    /// What it draws, and the power that is.
    #[must_use]
    pub fn power(&self, battery: Volts) -> Watts {
        let (across, amps) = self.draws(battery);
        across * amps
    }

    /// Whether its relay holds.
    #[must_use]
    pub const fn on(&self) -> bool {
        self.left > 0.0
    }

    /// The charge it has drawn, Ah.
    #[must_use]
    pub const fn drawn(&self) -> f64 {
        self.drawn / 3_600.0
    }

    /// The share of its wires that are whole.
    #[must_use]
    pub fn whole(&self) -> f64 {
        self.whole.iter().sum::<f64>() / PARTS
    }

    /// The share of the view that is clear through each strip.
    #[must_use]
    pub fn clear(&self) -> [f64; STRIPS] {
        let mut out = [1.0; STRIPS];
        for (out, strip) in out.iter_mut().zip(&self.strips) {
            *out = strip.clear();
        }
        out
    }

    /// The water, the ice, the hoarfrost and the snow on it, the mean over its strips.
    #[must_use]
    pub fn bears(&self) -> [KilogramsPerSquareMeter; 4] {
        let mut out = [KilogramsPerSquareMeter::new(0.0); 4];
        for strip in &self.strips {
            for (sum, m) in out.iter_mut().zip(strip.bears()) {
                *sum += m * (1.0 / PARTS);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests;
