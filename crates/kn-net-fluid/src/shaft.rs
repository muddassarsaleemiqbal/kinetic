//! The hydromechanical loss on a pump's or a motor's shaft, taken by the way power flows through it: a machine whose
//! shaft drives its oil takes `T = D Δp / η_hm` from the shaft, and one whose oil drives its shaft gives it
//! `T = η_hm D Δp` (Merritt, *Hydraulic Control Systems*, 1967, section 3.10). Between the two the switch is smooth
//! and monotone and never a source of energy (`docs/decisions.md`, §110): see [`short`].

use kn_units::Pascals;

/// The width of the switch between pumping and motoring, as a share of the machine's rated pressure times its rated
/// speed: at its rated pressure the torque goes from motor to pump over about `±(1 − η)` hundredths of its rated
/// speed.
const SWITCH: f64 = 0.01;

/// The least efficiency taken: below about 0.17 the motoring side's smooth switch would make the torque fall as the
/// pressure rises (see [`short`]); no working pump or motor comes near it.
const LEAST_EFFICIENCY: f64 = 0.2;

/// The efficiency a machine takes for `efficiency`: between 0.2 ([`LEAST_EFFICIENCY`]) and 1.
pub(crate) fn efficiency(efficiency: f64) -> f64 {
    kn_math::det::clamp(efficiency, LEAST_EFFICIENCY, 1.0)
}

/// The width of the switch between pumping and motoring in `Δp ω`, Pa·rad/s ([`SWITCH`]), for a machine rated at
/// `rated` pressure and `rated_speed` (rad/s).
pub(crate) fn width(rated: Pascals, rated_speed: f64) -> f64 {
    let width = SWITCH * (rated.value() * rated_speed).abs();
    // A floor far below any rated pressure times speed, so the switch never divides by zero.
    if width >= 1.0 { width } else { 1.0 }
}

/// The torque a machine of displacement `d` (m³/rad), [`efficiency`] `eta` and switch [`width`] `w` takes from its
/// shaft, turning at `rate`, with `rise` the pressure its rotation pushes its oil up (the pressure at the port the oil
/// leaves by turning forward, over the one it comes in by): `D Δp` times the ratio `1/η − short` while it pumps
/// (`s = Δp ω ≥ 0`) and `η + short` while its oil drives it (`s < 0`), [`short`] written apart so that far from the
/// switch it is `D Δp / η` or `η D Δp` to the bit. Negative where the oil drives the shaft.
pub(crate) fn taken(eta: f64, w: f64, d: f64, rise: f64, rate: f64) -> f64 {
    let s = rise * rate;
    let short = short(eta, w, s);
    if s >= 0.0 { d * rise / eta - d * rise * short } else { d * rise * eta + d * rise * short }
}

/// How far the torque's ratio to `D Δp` falls short of its value far from the switch, at `s = Δp ω`:
/// `k (1 − tanh(|s| / (k w)))`, with `k = 1/η − 1` pumping and `1 − η` motoring and `w` the switch's width.
///
/// So the ratio is `1 + k tanh(s / (k w))` on each side: 1 at `s = 0` (no loss either way), with the slope `1/w` and
/// no curvature there from both sides (`tanh`'s second derivative is zero at zero), so the torque and its slopes in
/// rate and pressure are continuous across the switch; it rises with `s`, so the torque never grows with the rate and
/// the drive line's damping stays `≥ 0`; it is `≥ 1` pumping and `≤ 1` motoring, so the shaft never gets more than the
/// oil gives nor the oil more than the shaft gives (`(ratio − 1) s ≥ 0`); and `s · ratio(s)` rises with `s` while
/// `1 − 1.2 k > 0` (the least of `tanh y + y sech² y` is −1.1997, at `y = −1.1997`), so the torque rises with the
/// pressure for `η` above 0.17 ([`LEAST_EFFICIENCY`]).
fn short(eta: f64, w: f64, s: f64) -> f64 {
    let k = if s >= 0.0 { 1.0 / eta - 1.0 } else { 1.0 - eta };
    if k > 0.0 { k * (1.0 - kn_math::det::tanh(s.abs() / (k * w))) } else { 0.0 }
}
