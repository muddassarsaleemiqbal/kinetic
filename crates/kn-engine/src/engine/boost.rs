//! The boost controller (decisions §220 and §248): a wastegate or a VGT's vanes, opened by a proportional law on boost
//! over its limit, with an optional integral that takes the proportional band's offset away, and an override that
//! opens on the exhaust manifold's pressure over the boost past a drive limit, or on the compressor wheel's rim speed past
//! what it is let run at: in thin air a turbocharger that held its boost would overspeed and burst.
//!
//! ```text
//! e     = (p_boost − p_limit) / band
//! d     = (p_exhaust − p_boost − drive) / band
//! s     = (U − U_most) / U_band
//! I    += e Δt / T_i                     clamped to [0, 1]; held while e > 0 and e + I ≥ 1 (anti-windup)
//! u     = max(clamp(e + I, 0, 1), clamp(d, 0, 1), clamp(s, 0, 1))
//! ```
//!
//! With no integral (`reset` 0) the law is §220's proportional one, `u = clamp(max(e, d), 0, 1)`: at its limit the
//! boost then stands over the limit by `band · u`, and its high gain cycles against a slow actuator on a set whose
//! wastegate holds the limit at rated (§244). The integral is the textbook PI with conditional integration against
//! windup (Åström and Hägglund, *Advanced PID Control*, ISA 2006, on windup; recalled), as the governor's is: it is held
//! only at the open end, and winds down freely to a shut actuator, so an engine brought back from its limit carries no
//! stored opening into its next load step.

/// The rim speed its controller lets a compressor wheel reach, and the speed over it that opens fully, m/s: a sixth under
/// what a cast wheel bursts at (an estimate).
const RIM: (f64, f64) = (520.0, 20.0);

/// The boost controller.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Boost {
    /// The boost limit, Pa absolute.
    pub limit: f64,
    /// The proportional band: the pressure over either limit that opens fully on the proportional term alone, Pa.
    pub band: f64,
    /// The most the exhaust manifold may stand over the boost, Pa (a VGT's vanes are never held shut against a
    /// choking turbine).
    pub drive: f64,
    /// The actuator's first-order time constant, s.
    pub lag: f64,
    /// The integral's reset time `T_i`, s; 0 for none (the proportional law alone).
    pub reset: f64,
}

impl Boost {
    /// The actuator's command, `[0, 1]`, at `(p_boost, p_exhaust)` (Pa) and the compressor wheel's rim speed `rim` (m/s),
    /// stepping the integral `integral` over `dt`.
    pub(super) fn command(&self, integral: &mut f64, (p_boost, p_exhaust): (f64, f64), rim: f64, dt: f64) -> f64 {
        let band = self.band.max(1.0);
        let e = (p_boost - self.limit) / band;
        let d = ((p_exhaust - p_boost - self.drive) / band).max((rim - RIM.0) / RIM.1);
        if self.reset <= 0.0 {
            return e.max(d).clamp(0.0, 1.0);
        }
        if !(e > 0.0 && e + *integral >= 1.0) {
            *integral = (*integral + e * dt / self.reset).clamp(0.0, 1.0);
        }
        (e + *integral).clamp(0.0, 1.0).max(d.clamp(0.0, 1.0))
    }
}
