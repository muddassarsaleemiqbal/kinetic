//! Holm's multi-pass softening (Holm, "Multi-pass behaviour of pneumatic tires", *J. Terramechanics* 6(3):47–71,
//! 1969; Senatore & Sandu, *J. Terramechanics* 48(4):265–276, 2011): a following wheel reloads the rut along its
//! stiff line, but cyclic shear softens the ground it reloads, so it yields again at `0.85–0.92 p_u` rather than at
//! `p_u` (`terrain.md` §3.3).

use kn_units::Pascals;

/// The ratio a reloaded rut yields at: the middle of Holm's 0.85–0.92.
pub const HOLM_RELOAD: f64 = 0.885;

/// The pressure at which a rut last pressed to `preconsolidation` yields again under a following wheel.
#[must_use]
pub fn reloaded_preconsolidation(preconsolidation: Pascals) -> Pascals {
    Pascals::new(HOLM_RELOAD * preconsolidation.value().max(0.0))
}
