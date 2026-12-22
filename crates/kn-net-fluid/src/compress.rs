//! A liquid's stored volume under pressure, with cavitation.
//!
//! Above its vapour pressure a liquid compresses by `ΔV = (V/β) p` (Merritt, *Hydraulic Control Systems*,
//! section 2.3). It cannot hold tension: a chamber emptied faster than it fills cavitates, its dissolved air and
//! vapour forming a cavity that takes up the volume while the pressure stays just above a perfect vacuum. Here the
//! cavity sets in smoothly about 5 kPa above a vacuum (gauge zero is a standard atmosphere, 101.325 kPa, ISO 2533)
//! and grows by a litre for each further 2 kPa, so no pressure falls below a vacuum; when the flow returns, the
//! cavity collapses first, at that floor, before the pressure rises (the column separation and rejoining of
//! Wylie & Streeter, *Fluid Transients in Systems*, section 8.6). Storing the volume itself, not `C dp/dt`, keeps
//! the backward-Euler step conservative.

/// A standard atmosphere, Pa (ISO 2533).
const ATMOSPHERE: f64 = 101_325.0;
/// Air's ratio of specific heats.
const GAMMA: f64 = 1.4;
/// Where the cavity forms (gauge, Pa) and the width over which it sets in.
const FLOOR: f64 = -ATMOSPHERE + 5000.0;
const WIDTH: f64 = 1000.0;
/// The cavity's compliance past the floor, m³/Pa: a litre for each 2 kPa.
const CAVITY: f64 = 5e-7;

/// Widths above the floor past which the cavity is taken as none: its volume there is under `e^−40` of its
/// scale, 2e-21 m³, whose change over a 1/240 s step is nine orders below a hydraulic node's flow tolerance
/// (1e-10 m³/s), and its compliance 2e-24 m³/Pa is under 1e-8 of a millilitre's. Finding it cost every volume an
/// `exp` and a `log1p` at every stamp, a ninth of a hydraulic rig's network step (core stress gate, round 6).
const FAR: f64 = 40.0;

/// The liquid that `air` (m³ at the atmosphere's pressure) makes room for by shrinking under gauge pressure `p`, and its derivative:
/// `1 − (p_a/p)^{1/n}` of it, as a gas squeezed too fast to lose its heat (Merritt, section 2.3). Below the atmosphere's pressure it
/// swells and pushes liquid out.
pub(crate) fn squeezed(p: f64, air: f64) -> (f64, f64) {
    if air <= 0.0 {
        return (0.0, 0.0);
    }
    let whole = kn_math::det::max(p + ATMOSPHERE, 1e3);
    let left = libm::pow(ATMOSPHERE / whole, 1.0 / GAMMA);
    (air * (1.0 - left), if p + ATMOSPHERE > 1e3 { air * left / (GAMMA * whole) } else { 0.0 })
}

/// The volume stored at gauge pressure `p` by a volume of compliance `cap` (V/β, m³/Pa), and its derivative.
pub(crate) fn stored(p: f64, cap: f64) -> (f64, f64) {
    // The cavity: a smooth max(floor − p, 0) (the softplus), its volume CAVITY times that.
    let z = (FLOOR - p) / WIDTH;
    let (soft, slope) = if z > 30.0 {
        (z, 1.0)
    } else if z < -FAR {
        (0.0, 0.0)
    } else {
        let e = libm::exp(z);
        (libm::log1p(e), e / (1.0 + e))
    };
    (cap * p - CAVITY * WIDTH * soft, cap + CAVITY * slope)
}
