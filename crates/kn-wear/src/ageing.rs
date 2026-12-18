//! The Arrhenius ageing clock that insulation and elastomers share: a rated life at a reference temperature, halving
//! every few kelvin, made exact at the reference and one halving above it (Montsinger's rule in IEC 60085's form).

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Seconds};

/// The Arrhenius constant B, in kelvin, that halves the life every `halving` above `reference`.
#[must_use]
pub fn activation(reference: Kelvin, halving: DeltaKelvin) -> f64 {
    let at = reference.value();
    let step = halving.value().max(1e-9);
    core::f64::consts::LN_2 * at * (at + step) / step
}

/// The life at a steady temperature: L(T) = L₀ exp(B (1/T − 1/T_ref)).
#[must_use]
pub fn life(rated: Seconds, reference: Kelvin, halving: DeltaKelvin, temperature: Kelvin) -> Seconds {
    let inverse = 1.0 / temperature.value().max(1.0) - 1.0 / reference.value().max(1.0);
    Seconds::new(rated.value() * det::exp(activation(reference, halving) * inverse))
}
