//! A pack's main fuse (`machines-storage.md` §3.2): what ends a short that its contactors cannot break.
//!
//! Its element is a strip with notches. The notches heat at once and give their heat to the strip in hundredths of a second, and the strip
//! gives its own to the end caps in a minute: two lags on `(I / I_least)²`, `I_least` the current that melts it in the end. So it
//! melts on `∫I² dt` alone in a dead short (IEC 60269-1's pre-arcing `I²t`) and by time and current under an overload.
//!
//! What opens is an arc, and a direct current gives it no zero to go out at. A fuse made for the pack's voltage quenches it in sand. One made for
//! less ([`Fuse::made_for`]; a truck's strip fuse, 58 V, ISO 8820-5) burns on at about that voltage, and holds back nothing of a short.

use kn_units::{Amps, Joules, Volts};

/// The least current that melts it over its rating (IEC 60269-4's `gR` and `gS` fuses must not melt at 1.1 of it and must by 1.6).
const LEAST: f64 = 1.35;
/// The notches' lag and the strip's, s, and the notches' share of the whole rise (estimates: a 350 A fuse for a car's pack melts
/// on some 18,000 A²s, and at twice its rating in some 20 s).
const LAGS: [f64; 2] = [0.02, 60.0];
const NOTCHES: f64 = 0.25;

/// A pack's main fuse.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fuse {
    /// Its rating, A.
    rated: f64,
    /// The notches' own warmth over the strip's and the strip's, each a share of what melts it.
    warm: [f64; 2],
    blown: bool,
    /// The voltage it can open on, V.
    #[serde(default = "any")]
    made_for: f64,
    /// Whether it burns on, blown, and what that has given off, J.
    #[serde(default)]
    arcing: bool,
    #[serde(default)]
    burnt: f64,
}

const fn any() -> f64 {
    f64::INFINITY
}

/// The arc's roots' resistance, Ω, and the current it goes out at, A (estimates).
const ROOTS: f64 = 2e-3;
const DIES: f64 = 1.0;

impl Fuse {
    /// A sound one, cold.
    #[must_use]
    pub const fn new(rated: Amps) -> Self {
        Self { rated: rated.value(), warm: [0.0; 2], blown: false, made_for: any(), arcing: false, burnt: 0.0 }
    }

    /// One made for `volts` at most.
    #[must_use]
    pub const fn made_for(self, volts: Volts) -> Self {
        Self { made_for: volts.value(), ..self }
    }

    /// Whether it burns on, blown, and the energy that has given off.
    #[must_use]
    pub const fn arcing(&self) -> (bool, Joules) {
        (self.arcing, Joules::new(self.burnt))
    }

    /// What it takes off a pack of `emf`, V, and adds to its resistance, Ω: `None` once it has opened.
    pub(crate) fn path(&self, emf: f64) -> Option<(f64, f64)> {
        match (self.blown, self.arcing && emf > self.made_for) {
            (false, _) => Some((0.0, 0.0)),
            (true, true) => Some((self.made_for, ROOTS)),
            (true, false) => None,
        }
    }

    /// Whether it has blown.
    #[must_use]
    pub const fn is_blown(&self) -> bool {
        self.blown
    }

    /// How near it is to melting, 1 as it does.
    #[must_use]
    pub fn heated(&self) -> f64 {
        let [notches, strip] = self.warm;
        NOTCHES * notches + (1.0 - NOTCHES) * strip
    }

    /// What it melts on in a dead short, A²s.
    #[must_use]
    pub fn melts_on(&self) -> f64 {
        let least = LEAST * self.rated;
        least * least * LAGS[0] / NOTCHES
    }

    /// `dt` s of `current` A through it.
    pub(crate) fn step(&mut self, current: f64, dt: f64) {
        if self.blown {
            self.arcing &= current > DIES;
            if self.arcing {
                self.burnt += (self.made_for + ROOTS * current) * current * dt;
            }
            return;
        }
        let over = current / (LEAST * self.rated).max(1e-9);
        for (w, lag) in self.warm.iter_mut().zip(LAGS) {
            // Exact for a current that holds through the step: a short's step is a good part of the notches' lag.
            *w += (over * over - *w) * (1.0 - kn_math::det::exp(-dt / lag));
        }
        self.blown = self.heated() >= 1.0;
        self.arcing = self.blown;
    }
}
