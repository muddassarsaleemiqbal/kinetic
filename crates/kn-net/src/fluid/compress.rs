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
/// Where the cavity forms (gauge, Pa) and the width over which it sets in.
const FLOOR: f64 = -ATMOSPHERE + 5000.0;
const WIDTH: f64 = 1000.0;
/// The cavity's compliance past the floor, m³/Pa: a litre for each 2 kPa.
const CAVITY: f64 = 5e-7;

/// The volume stored at gauge pressure `p` by a volume of compliance `cap` (V/β, m³/Pa), and its derivative.
pub(crate) fn stored(p: f64, cap: f64) -> (f64, f64) {
    // The cavity: a smooth max(floor − p, 0) (the softplus), its volume CAVITY times that.
    let z = (FLOOR - p) / WIDTH;
    let (soft, slope) = if z > 30.0 {
        (z, 1.0)
    } else {
        let e = libm::exp(z);
        (libm::log1p(e), e / (1.0 + e))
    };
    (cap * p - CAVITY * WIDTH * soft, cap + CAVITY * slope)
}
