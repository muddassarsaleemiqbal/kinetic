//! A planing hull's lift, trim and resistance (`docs/design/air-water-hydro.md` §4.3), from Savitsky's empirical
//! equations for a prismatic planing surface (D. Savitsky, "Hydrodynamic design of planing hulls", *Marine
//! Technology* 1 (1), 1964), with `τ` the trim and `β` the deadrise in degrees, `λ` the mean wetted length over the
//! beam `b`, and `C_V = V / √(g b)`:
//!
//! - lift of a flat plate, `C_L0 = τ^1.1 (0.0120 λ^½ + 0.0055 λ^(5/2) / C_V²)`, reduced by deadrise to
//!   `C_Lβ = C_L0 − 0.0065 β C_L0^0.6`, the lift being `½ ρ V² b² C_Lβ`;
//! - its centre of pressure `l_p / (λ b) = 0.75 − 1 / (5.21 C_V² / λ² + 2.39)` forward of the transom;
//! - the mean bottom velocity `V₁ = V (1 − (0.0120 λ^½ τ^1.1 − 0.0065 β (0.0120 λ^½ τ^1.1)^0.6) / (λ cos τ))^½`,
//!   slowed by the bottom's own pressure, and its friction `½ ρ V₁² λ b² C_F / cos β` with the ITTC line;
//! - for a hull whose weight, thrust and friction all pass through its centre of gravity, the equilibrium: the lift
//!   carries the weight, the centre of pressure lies under the centre of gravity, and the resistance is
//!   `Δ tan τ + D_f / cos τ`.
//!
//! The equations hold for `2° ≤ τ ≤ 15°`, `λ ≤ 4` and `0.6 ≤ C_V ≤ 13` (Savitsky 1964); outside them they are
//! extrapolated, and the equilibrium is searched for between 0.5° and 20° of trim.
//!
//! [`Bottom`] reads the beam, the deadrise and the keel from a built shell, and [`spray`] is the drag of the whisker
//! spray thrown out ahead of where the bottom's water parts (D. Savitsky, M. DeLorme and R. Datla, "Inclusion of whisker
//! spray drag in performance prediction method for high-speed planing hulls", *Marine Technology* 44 (1), 2007), which
//! the equilibrium leaves out.

use kn_math::det;
use kn_units::{CubicMetersPerSecond, Kilograms, Meters, MetersPerSecond, Newtons, Radians};

use crate::Water;
use crate::resist::friction_line;

mod bottom;

pub use bottom::{Bottom, Stance};

/// A prismatic planing bottom: its chine beam and deadrise.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Planing {
    /// The beam between the chines, `b`.
    pub beam: Meters,
    /// The bottom's deadrise angle `β`.
    pub deadrise: Radians,
}

/// A planing hull at steady speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Equilibrium {
    /// The running trim `τ`.
    pub trim: Radians,
    /// The mean wetted length over the beam, `λ`.
    pub wetted: f64,
    /// The bottom's friction `D_f`, along the bottom.
    pub friction: Newtons,
    /// The whole resistance, `Δ tan τ + D_f / cos τ`.
    pub resistance: Newtons,
}

/// A base kept positive before a fractional power.
fn positive(x: f64) -> f64 {
    det::max(x, 1e-12)
}

/// Savitsky's lift coefficient `C_Lβ` at `trim`, wetted length ratio `wetted`, speed coefficient `speed` (`C_V`) and
/// `deadrise`.
#[must_use]
pub fn lift_coefficient(trim: Radians, wetted: f64, speed: f64, deadrise: Radians) -> f64 {
    let flat = flat_lift(trim.to_degrees(), wetted, speed);
    flat - 0.0065 * deadrise.to_degrees() * det::pow(positive(flat), 0.6)
}

/// The flat plate's `C_L0` at trim `tau` degrees.
fn flat_lift(tau: f64, wetted: f64, speed: f64) -> f64 {
    let lambda = positive(wetted);
    det::pow(positive(tau), 1.1)
        * (0.0120 * det::sqrt(lambda) + 0.0055 * det::pow(lambda, 2.5) / positive(speed * speed))
}

/// The centre of pressure's distance forward of the transom over the mean wetted length, `l_p / (λ b)`.
#[must_use]
pub fn pressure_centre(wetted: f64, speed: f64) -> f64 {
    let lambda = positive(wetted);
    0.75 - 1.0 / (5.21 * speed * speed / (lambda * lambda) + 2.39)
}

/// The mean speed of the water along the wetted bottom, `V₁`, at hull speed `speed`.
#[must_use]
pub fn bottom_speed(speed: MetersPerSecond, trim: Radians, wetted: f64, deadrise: Radians) -> MetersPerSecond {
    let lambda = positive(wetted);
    let x = 0.0120 * det::sqrt(lambda) * det::pow(positive(trim.to_degrees()), 1.1);
    let slowing = (x - 0.0065 * deadrise.to_degrees() * det::pow(positive(x), 0.6)) / (lambda * det::cos(trim.value()));
    MetersPerSecond::new(speed.value() * det::sqrt(positive(1.0 - slowing)))
}

/// The steady running trim, wetted length and resistance of `hull` carrying `mass` at `speed` through `water`, its
/// centre of gravity `centre` forward of the transom. `None` when no trim in the search range balances it: too slow
/// to plane, or the centre of gravity beyond the reach of the centre of pressure.
#[must_use]
pub fn equilibrium(
    hull: &Planing,
    mass: Kilograms,
    centre: Meters,
    speed: MetersPerSecond,
    water: &Water,
) -> Option<Equilibrium> {
    let b = hull.beam.value();
    let v = speed.value();
    let weight = mass.value() * water.gravity.value();
    let cv = v / det::sqrt(water.gravity.value() * b);
    let needed = weight / (0.5 * water.density.value() * v * v * b * b);
    let beta = hull.deadrise.to_degrees();
    let flat = bisect(|c| c - 0.0065 * beta * det::pow(positive(c), 0.6) - needed, (needed, 1.0))?;
    let wetted_at = |tau: f64| bisect(|l| flat_lift(tau, l, cv) - flat, (1e-6, 20.0));
    let tau = bisect(
        |tau| wetted_at(tau).map_or(f64::NAN, |l| pressure_centre(l, cv) * l * b - centre.value()),
        (0.5, 20.0),
    )?;
    let wetted = wetted_at(tau)?;
    let trim = Radians::from_degrees(tau);
    let friction = friction(hull, (trim, wetted), speed, water).value();
    let resistance = weight * det::tan(trim.value()) + friction / det::cos(trim.value());
    Some(Equilibrium { trim, wetted, friction: Newtons::new(friction), resistance: Newtons::new(resistance) })
}

/// The bottom's friction `D_f = ½ ρ V₁² λ b² C_F / cos β` at `trim` and mean wetted length ratio `wetted`, along it.
#[must_use]
pub fn friction(hull: &Planing, (trim, wetted): (Radians, f64), speed: MetersPerSecond, water: &Water) -> Newtons {
    let (b, density) = (hull.beam.value(), water.density.value());
    let v1 = bottom_speed(speed, trim, wetted, hull.deadrise).value();
    let line = friction_line(density * v1 * wetted * b / water.viscosity.value());
    Newtons::new(0.5 * density * v1 * v1 * wetted * b * b * line / det::cos(hull.deadrise.value()))
}

/// The whisker spray's drag along the bottom at `trim`: `½ ρ V² Δλ b² C_F` with `Δλ = cos Θ / (4 sin 2α cos β)`,
/// `tan α = π tan τ / (2 tan β)` the spray root's angle to the keel in plan and `Θ = 2α / cos β` the angle the spray leaves
/// it at; past square to the keel it pushes instead, which is left out. `C_F` is the ITTC line's along the spray's mean
/// path, `b / (4 sin 2α cos β)`. A flat bottom throws none. The formula is from memory of the paper: its area was checked
/// against its geometry, not its text.
#[must_use]
pub fn spray(hull: &Planing, trim: Radians, speed: MetersPerSecond, water: &Water) -> Newtons {
    let (b, rise, v) = (hull.beam.value(), det::tan(hull.deadrise.value()), speed.value());
    let alpha = det::atan2(0.5 * core::f64::consts::PI * det::tan(trim.value()), rise);
    let across = 4.0 * det::sin(2.0 * alpha) * det::cos(hull.deadrise.value());
    let leaving = det::cos(det::min(2.0 * alpha / det::cos(hull.deadrise.value()), core::f64::consts::PI));
    if across <= 1e-3 || leaving <= 0.0 {
        return Newtons::new(0.0);
    }
    let reynolds = water.density.value() * v * b / across / water.viscosity.value();
    Newtons::new(0.5 * water.density.value() * v * v * b * b * leaving / across * friction_line(reynolds))
}

/// The water a planing bottom throws up on each side of it ([`sheet`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sheet {
    /// How much of it a second.
    pub rate: CubicMetersPerSecond,
    /// How far aft of where the keel meets the water the last of it leaves, at the chine.
    pub long: Meters,
    /// How it leaves in still water: ahead with the hull, out to its side and up, m/s.
    pub leaves: [MetersPerSecond; 3],
}

/// The spray of a planing bottom at `trim` on each side, before its chines are in the water: a wedge that goes in at `V sin τ` has a jet at its edge `c tan² β / 2π` thick with `c` wetted (H. Wagner, *ZAMM* 12, 1932;
/// O. Faltinsen, *Hydrodynamics of High-Speed Marine Vehicles*, 2005, ch. 8), into which water goes as fast as that edge runs out. Summed from the keel to the chine that is
/// `V b² tan² β / 16π`, whatever the trim. It leaves along the bottom as fast as it came, turned about the edge as light is by a mirror (Savitsky, DeLorme and Datla 2007).
#[must_use]
pub fn sheet(hull: &Planing, trim: Radians, speed: MetersPerSecond) -> Sheet {
    let pi = core::f64::consts::PI;
    let (b, v, trim) = (hull.beam.value(), det::max(speed.value(), 0.0), det::max(trim.value(), 1e-4));
    let (rise, (sin, cos)) = (det::tan(hull.deadrise.value()), det::sin_cos(hull.deadrise.value()));
    let alpha = det::atan2(0.5 * pi * det::tan(trim), rise);
    let turned = det::min(2.0 * alpha / cos, pi);
    let aside = v * det::sin(turned);
    Sheet {
        rate: CubicMetersPerSecond::new(v * b * b * rise * rise / (16.0 * pi)),
        long: Meters::new(b * rise / (pi * det::tan(trim))),
        leaves: [v * (1.0 - det::cos(turned)), aside * cos, aside * sin].map(MetersPerSecond::new),
    }
}

/// The root of `f` between `lo` and `hi` by bisection, or `None` when `f` does not change sign between them.
fn bisect(f: impl Fn(f64) -> f64, (mut lo, mut hi): (f64, f64)) -> Option<f64> {
    let mut f_lo = f(lo);
    let f_hi = f(hi);
    if !(f_lo.is_finite() && f_hi.is_finite()) || (f_lo > 0.0) == (f_hi > 0.0) {
        return None;
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        let f_mid = f(mid);
        if (f_mid > 0.0) == (f_lo > 0.0) {
            lo = mid;
            f_lo = f_mid;
        } else {
            hi = mid;
        }
    }
    Some(0.5 * (lo + hi))
}

#[cfg(test)]
mod tests;
