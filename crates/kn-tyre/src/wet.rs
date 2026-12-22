//! Water (`tyres.md` §4.2): the tread's drainage, wet grip as the tread wears, and dynamic hydroplaning.
//!
//! **Hydroplaning** (Horne & Dreher, NASA TN D-2056, 1963; Gengenbach, ATZ 70, 1968): the onset speed
//!
//! ```text
//! V_H = (6.36 / 3.6) √p_kPa · (0.002 · drainage / d_w)^0.2        m/s
//! ```
//!
//! is Horne and Dreher's `9 √p_psi` knots (to 0.2 %) at 2 mm of water and full drainage, with Gengenbach's water-depth
//! exponent. Past it the grip ramps smoothly down to 10 % at `1.35 V_H`.
//!
//! **Wet grip as the tread wears** (ADAC tread tests): below 0.5 mm of water the grooves drain freely; from 0.5 to
//! 1.0 mm the tread's loss comes in, and it grows linearly with wear, 1.65 times the new tyre's at the 1.6 mm limit
//! and on toward bald. The new tyre's loss, 0.339, is the one that makes a 1.6 mm tyre stop 1.5 times as far as an
//! 8 mm one, ADAC's ~32 m against ~48 m from 80 km/h (§173).
//!
//! **Water's drag** (Horne, Joyner and Leland, *Studies of the Retardation Force Developed on an Aircraft Tire Rolling in
//! Slush or Water*, NASA TN D-552, 1960): a tyre throws the water in its way aside, and pays for it by the square of its
//! speed on the area it cuts, its width by the water's depth,
//!
//! ```text
//! D = C_D ½ ρ V² b d_w                    C_D = 0.70 to 0.75
//! ```
//!
//! Past hydroplaning it rises on the water and cuts less of it, and the drag falls off (TN D-2056); here it is held at
//! what it was at the onset, as neither report gives the law it falls by.

use kn_units::{Meters, MetersPerSecond, Newtons, Pascals};

use crate::thermal::Tread;

/// Water this shallow drains through the grooves.
pub const DRAINS: Meters = Meters::new(0.5e-3);

/// Water this deep takes the tread's full loss.
const FLOODED: f64 = 1.0e-3;

/// The new tread's share of grip lost in flooding water.
pub const NEW_LOSS: f64 = 0.339;

/// How much more a tread at the legal limit loses than a new one.
pub const WORN_LOSS: f64 = 1.65;

/// The grip left well past the hydroplaning speed.
pub const AQUAPLANE_GRIP: f64 = 0.10;

/// The drag coefficient of a tyre in standing water.
pub const WATER_DRAG: f64 = 0.75;

/// Water's density, kg/m³.
const WATER: f64 = 1_000.0;

/// The least drainage a tread keeps: a bald tyre still sheds some water at its shoulders.
const LEAST_DRAINAGE: f64 = 0.1;

/// The tread's drainage: its depth's share of new, at least 0.1.
#[must_use]
pub fn drainage(tread: &Tread) -> f64 {
    let new = tread.new.value();
    if new.is_nan() || new <= 0.0 {
        return LEAST_DRAINAGE;
    }
    (tread.depth.value() / new).clamp(LEAST_DRAINAGE, 1.0)
}

/// The hydroplaning onset speed at gauge pressure `gauge` in water `water` deep, with drainage `drainage`; infinite
/// in water that drains.
#[must_use]
pub fn hydroplaning_speed(gauge: Pascals, water: Meters, drainage: f64) -> MetersPerSecond {
    let d = water.value();
    if d.is_nan() || d <= DRAINS.value() {
        return MetersPerSecond::new(f64::INFINITY);
    }
    let p = gauge.to_kilopascals().max(0.0);
    MetersPerSecond::new(6.36 / 3.6 * libm::sqrt(p) * libm::pow(0.002 * drainage.max(0.0) / d, 0.2))
}

/// The grip left at `speed` against onset speed `onset`: 1 below it, falling smoothly to 0.1 at `1.35 V_H`.
#[must_use]
pub fn aquaplane(speed: MetersPerSecond, onset: MetersPerSecond) -> f64 {
    let (v, h) = (speed.value().abs(), onset.value());
    if v <= h || h.is_nan() {
        return 1.0;
    }
    let x = ((v - h) / (0.35 * h)).min(1.0);
    1.0 - (1.0 - AQUAPLANE_GRIP) * x * x * (3.0 - 2.0 * x)
}

/// The share of grip the tread keeps in water `water` deep: one where it drains, `1 − L` where flooded, with
/// `L = 0.339 (1 + 0.65 s)` and `s` the tread's wear toward the legal limit.
#[must_use]
pub fn wet_grip(tread: &Tread, water: Meters) -> f64 {
    let d = water.value();
    if d.is_nan() || d <= DRAINS.value() {
        return 1.0;
    }
    let x = ((d - DRAINS.value()) / (FLOODED - DRAINS.value())).min(1.0);
    let flood = x * x * (3.0 - 2.0 * x);
    let loss = NEW_LOSS * (1.0 + (WORN_LOSS - 1.0) * tread.worn_share());
    1.0 - flood * loss.min(0.95)
}

/// The grip multiplier in water: the tread's wet grip times hydroplaning's.
#[must_use]
pub fn grip(tread: &Tread, water: Meters, gauge: Pascals, speed: MetersPerSecond) -> f64 {
    wet_grip(tread, water) * aquaplane(speed, hydroplaning_speed(gauge, water, drainage(tread)))
}

/// The drag of water `water` deep on a tyre `width` wide rolling through it at `speed`, hydroplaning from `onset`.
#[must_use]
pub fn drag(water: Meters, width: Meters, speed: MetersPerSecond, onset: MetersPerSecond) -> Newtons {
    let v = speed.value().abs().min(onset.value());
    let area = water.value().max(0.0) * width.value().max(0.0);
    let force = WATER_DRAG * 0.5 * WATER * v * v * area;
    Newtons::new(if force.is_finite() { force } else { 0.0 })
}

#[cfg(test)]
mod tests;
