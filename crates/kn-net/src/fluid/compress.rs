//! A liquid's stored volume under pressure, with cavitation.
//!
//! Above zero gauge pressure a liquid compresses by `ΔV = (V/β) p` (Merritt, section 2.3). Below it, the air
//! dissolved in the oil comes out and the liquid cannot hold tension: the effective bulk modulus falls away as the
//! pressure falls (the trend Merritt's figure 2-5 shows for oil with entrained air), so a chamber being emptied
//! by a moving piston bottoms out near −1 bar instead of pulling an impossible vacuum. Here the compliance grows
//! as `1 − 2p/p_s` below zero (`ΔV = (V/β)(p − p²/p_s)`): 21 times at −1 bar. A steeper (exponential) law made the
//! coupling's linear step overshoot. Storing the volume itself, not `C dp/dt`, keeps the backward-Euler step
//! conservative.

/// The pressure scale of air release, Pa.
const RELEASE: f64 = 1e4;

/// The volume stored at gauge pressure `p` by a volume of compliance `cap` (V/β, m³/Pa), and its derivative.
pub(crate) fn stored(p: f64, cap: f64) -> (f64, f64) {
    if p >= 0.0 { (cap * p, cap) } else { (cap * (p - p * p / RELEASE), cap * (1.0 - 2.0 * p / RELEASE)) }
}
