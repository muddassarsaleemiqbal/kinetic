//! A turboshaft's fuel control: it holds the gas generator at the speed its lever asks and the output at its own, inside what the pressure behind the compressor
//! says may be burnt without surging it or putting the flame out (Saravanamuttoo et al., section 10.4: fuel over pressure limits).

use super::Turboshaft;

/// A fuel control.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FuelControl {
    /// The gas generator's speed at idle, a share of full.
    pub idle: f64,
    /// The most and the least fuel for the pressure behind the compressor, shares of what they are to one another at full power.
    pub most: f64,
    /// See [`FuelControl::most`].
    pub least: f64,
    /// How far under its set speed the output has to be for full power, a share of it.
    pub droop: f64,
    /// What it gives now, a share of full fuel, that it settled on by itself.
    held: f64,
}

/// What it asks for a share of speed wanted, and how fast it settles, 1/s.
const GAINS: (f64, f64) = (6.0, 5.0);

/// The share of its most fuel it gives a gas generator that hardly turns, and how fast that grows with its speed.
const START: (f64, f64) = (0.45, 0.9);

impl FuelControl {
    /// As built.
    #[must_use]
    pub const fn new() -> Self {
        Self { idle: 0.62, most: 1.25, least: 0.35, droop: 0.06, held: 0.0 }
    }

    /// The fuel for the coming `dt` s, kg/s: none with the lever `shut`; else what holds `engine` between idle and full as the output turns at `output` of its set speed.
    pub fn meter(&mut self, engine: &Turboshaft, shut: bool, output: f64, dt: f64) -> f64 {
        if shut {
            self.held = 0.0;
            return 0.0;
        }
        let full = engine.rating();
        let asks = ((1.0 - output) / self.droop).clamp(0.0, 1.0);
        let wants = self.idle + (1.0 - self.idle) * kn_math::det::sqrt(asks);
        let short = wants - engine.spins();
        let burns = engine.does().pressure / (full.ratio * 101_325.0);
        // A slow compressor has less to spare.
        let spare = (START.0 + START.1 * engine.spins()).min(1.0);
        let (least, most) = (self.least * burns, self.most * burns * spare);
        let gives = self.held + GAINS.0 * short;
        // What it settles on moves only while it is free to give it.
        if (least..most).contains(&gives) || (gives >= most && short < 0.0) || (gives <= least && short > 0.0) {
            self.held = (self.held + GAINS.1 * short * dt).clamp(0.0, 1.2);
        }
        gives.clamp(least, most.max(least)) * full.fuel
    }
}

impl Default for FuelControl {
    fn default() -> Self {
        Self::new()
    }
}
