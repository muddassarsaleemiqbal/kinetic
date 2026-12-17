//! Kalker's linear creep coefficients.

use kn_units::Meters;

/// The narrowest and widest ratio of the contact's semi-axes the fits hold for (Ayasse and Chollet).
const RANGE: (f64, f64) = (1.0 / 25.0, 25.0);

/// Kalker's coefficients for an elliptic contact.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Kalker {
    /// `C₁₁`, longitudinal.
    pub c11: f64,
    /// `C₂₂`, lateral.
    pub c22: f64,
    /// `C₂₃`, lateral force from spin.
    pub c23: f64,
}

/// Kalker's coefficients for steel on steel, with `along` the contact's semi-axis in the rolling direction and
/// `across` the one across it; `None` for an axis that is not positive. The ratio is held within 1/25 to 25.
///
/// These are the polynomial fits of Kalker's tables by Ayasse and Chollet (Iwnicki, *Handbook of Railway Vehicle
/// Dynamics*, 2006, ch. 4), in the ratio `x` of the rolling semi-axis to the cross one:
///
/// ```text
/// C₁₁ = 3.2893 + 0.975 x − 0.012 x²
/// C₂₂ = 2.4014 + 1.3179 x − 0.02 x²
/// C₂₃ = 0.4147 + 1.0184 x + 0.0565 x² − 0.0013 x³
/// ```
///
/// The fits are quoted with `b/a` as their variable; it is read as the rolling semi-axis over the cross one because
/// that is where Kalker's exact limit lies: a contact short in the rolling direction is the two-dimensional strip,
/// `C₁₁ → π²/(4(1 − ν))` (Kalker 1967), 3.2899 for `ν = 0.25` against the fit's 3.2893, and `C₂₂ → π²/4`, 2.467 against
/// 2.401.
#[must_use]
pub fn kalker(along: Meters, across: Meters) -> Option<Kalker> {
    let (a, b) = (along.value(), across.value());
    if a.is_nan() || a <= 0.0 || b.is_nan() || b <= 0.0 {
        return None;
    }
    let x = (a / b).clamp(RANGE.0, RANGE.1);
    Some(Kalker {
        c11: 3.2893 + 0.975 * x - 0.012 * x * x,
        c22: 2.4014 + 1.3179 * x - 0.02 * x * x,
        c23: 0.4147 + 1.0184 * x + 0.0565 * x * x - 0.0013 * x * x * x,
    })
}
