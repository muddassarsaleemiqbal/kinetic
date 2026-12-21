//! A pin lug (`damage-wear-structure.md` §4.3; ASME BTH-1:2020 §3-3.3): a plate with a hole a pin bears in, loaded
//! along the plate towards its rounded end. It gives at the least of four limit states, taken here at their nominal
//! strengths (the standard's design factor `1.20 N_d` left out, since this is the real break):
//!
//! 1. tension across the net section beside the hole, `P_t = 2 t b_eff f_u C_r`;
//! 2. fracture of the single plane beyond the hole, `P_b = C_r f_u [1.13 (R − D_h/2) + 0.92 b_eff / (1 + b_eff/D_h)] t`;
//! 3. shear tear-out on two planes, `P_v = 0.70 f_u · 2 [a + D_p/2 (1 − cos φ)] t`, `φ = 55° D_p / D_h`;
//! 4. bearing under the pin, `P_p = 1.8 f_y D_p t` (AISC 360 §J7, the design's choice).
//!
//! Here `C_r = 1 − 0.275 √(1 − D_p²/D_h²)` takes the pin's fit, `b_eff` is the width beside the hole no more than
//! `4t` nor `0.6 (f_u/f_y) √(D_h/b) b`, `a` is the end distance from the hole's edge to the plate's end along the
//! load, and `R = a + D_h/2`.

use kn_units::{Meters, Newtons, Pascals};

/// A pin lug.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lug {
    /// The pin's diameter `D_p`.
    pub pin: Meters,
    /// The hole's diameter `D_h`.
    pub hole: Meters,
    /// The plate's thickness `t`.
    pub thickness: Meters,
    /// The plate's width beside the hole on each side, square to the load, `b`.
    pub width: Meters,
    /// The end distance from the hole's edge to the plate's end along the load, `a`.
    pub end: Meters,
    /// The plate's yield strength `f_y`.
    pub yield_strength: Pascals,
    /// The plate's ultimate strength `f_u`.
    pub ultimate: Pascals,
}

/// A lug's four limit states.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LugStrength {
    /// Tension across the net section.
    pub net_tension: Newtons,
    /// Fracture of the single plane beyond the hole.
    pub single_plane: Newtons,
    /// Shear tear-out on two planes.
    pub tear_out: Newtons,
    /// Bearing under the pin.
    pub bearing: Newtons,
}

impl LugStrength {
    /// The least of the four: the load that breaks the lug.
    #[must_use]
    pub fn least(&self) -> Newtons {
        let all = [self.net_tension, self.single_plane, self.tear_out, self.bearing];
        Newtons::new(all.iter().map(|n| n.value()).fold(f64::INFINITY, f64::min))
    }
}

impl Lug {
    /// The pin's fit factor `C_r` (1 for a pin as big as its hole).
    #[must_use]
    pub fn fit(&self) -> f64 {
        let (dp, dh) = (self.pin.value(), self.hole.value());
        if dh <= 0.0 {
            return 0.0;
        }
        let r = (dp / dh).min(1.0);
        1.0 - 0.275 * kn_math::det::sqrt((1.0 - r * r).max(0.0))
    }

    /// The width beside the hole that carries load, `b_eff`.
    #[must_use]
    pub fn effective_width(&self) -> Meters {
        let (b, t, dh) = (self.width.value(), self.thickness.value(), self.hole.value());
        let (fy, fu) = (self.yield_strength.value(), self.ultimate.value());
        let limit = if b > 0.0 && fy > 0.0 { 0.6 * fu / fy * kn_math::det::sqrt(dh / b) * b } else { 0.0 };
        Meters::new(b.min(4.0 * t).min(limit).max(0.0))
    }

    /// Its four limit states.
    #[must_use]
    pub fn strength(&self) -> LugStrength {
        let (dp, dh, t, a) = (self.pin.value(), self.hole.value(), self.thickness.value(), self.end.value());
        let (fy, fu, cr, b) =
            (self.yield_strength.value(), self.ultimate.value(), self.fit(), self.effective_width().value());
        let single = if dh > 0.0 { 1.13 * a + 0.92 * b / (1.0 + b / dh) } else { 0.0 };
        let phi = if dh > 0.0 { 55.0_f64.to_radians() * dp / dh } else { 0.0 };
        LugStrength {
            net_tension: Newtons::new(2.0 * t * b * fu * cr),
            single_plane: Newtons::new(cr * fu * single * t),
            tear_out: Newtons::new(0.70 * fu * 2.0 * (a + dp / 2.0 * (1.0 - kn_math::det::cos(phi))) * t),
            bearing: Newtons::new(1.8 * fy * dp * t),
        }
    }
}
