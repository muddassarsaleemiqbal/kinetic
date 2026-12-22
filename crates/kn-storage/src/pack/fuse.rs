//! A pack's main fuse (`machines-storage.md` §3.2): what ends a short that its contactors cannot break.
//!
//! Its element is a strip with notches. The notches heat at once and give their heat to the strip in hundredths of a second, and the strip
//! gives its own to the end caps in a minute: two lags on `(I / I_least)²`, `I_least` the current that melts it in the end. So it
//! melts on `∫I² dt` alone in a dead short (IEC 60269-1's pre-arcing `I²t`) and by time and current under an overload.

use kn_units::Amps;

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
}

impl Fuse {
    /// A sound one, cold.
    #[must_use]
    pub const fn new(rated: Amps) -> Self {
        Self { rated: rated.value(), warm: [0.0; 2], blown: false }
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
            return;
        }
        let over = current / (LEAST * self.rated).max(1e-9);
        for (w, lag) in self.warm.iter_mut().zip(LAGS) {
            // Exact for a current that holds through the step: a short's step is a good part of the notches' lag.
            *w += (over * over - *w) * (1.0 - kn_math::det::exp(-dt / lag));
        }
        self.blown = self.heated() >= 1.0;
    }
}
