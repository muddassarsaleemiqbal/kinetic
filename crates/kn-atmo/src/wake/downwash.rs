//! A rotor's slipstream and its wall jet on the ground (§5.1).
//!
//! - **Slipstream** (momentum theory with Leishman's far-wake form, *Principles of Helicopter Aerodynamics*, 2nd ed.
//!   2006, §2.14; Bramwell 2001 ch. 3): with `ξ = s / R` along the wake, the downwash on the axis is
//!   `v(s) = v_i (1 + ξ / √(1 + ξ²)) e^(−s / 8R)`, from `v_i` at the disk toward `2 v_i`, and the wake contracts so
//!   mass is kept, `R_w = R / √(1 + ξ / √(1 + ξ²))`, from `R` to `R / √2`; past `2 R` it spreads `0.08 s` by
//!   entrainment.
//!   Across the wake the speed falls as `e^(−(r / R_w)⁴)`.
//! - **Wall jet** where the wake meets the ground within `4 R` (Glauert, "The wall jet", JFM 1, 1956; Ferguson,
//!   *Rotorwash Analysis Handbook*, DOT/FAA/RD-93/31, 1994): radially outward at
//!   `1.45 v_i (R / max(r, 1.2 R))^0.85 f(z / δ)`, `δ = 0.08 r`, with Verhoff's profile
//!   `f(η) = 1.48 η^(1/7) (1 − erf(0.68 η))` (Verhoff, "The two-dimensional turbulent wall jet with and without an
//!   external free stream", Princeton University report 626, 1963).

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond};

/// The slipstream's e-folding length in radii (§5.1).
const DECAY_RADII: f64 = 8.0;
/// Where entrainment starts to widen the wake, in radii.
const SPREAD_START: f64 = 2.0;
/// How fast it widens, a metre a metre.
const SPREAD: f64 = 0.08;
/// How far out, in its own radii, the slipstream is still counted: `e^(−81)` of it is left there.
const EDGE: f64 = 3.0;
/// How high, in its half-thicknesses, the wall jet still blows: `1 − erf(0.68 · 9)` is nothing at all in double precision.
const JET_TOP: f64 = 9.0;
/// How high above the ground, in radii along the wake, the slipstream still makes a wall jet.
const JET_REACH: f64 = 4.0;
/// The wall jet's top speed as a share of the induced velocity.
const JET_PEAK: f64 = 1.45;
/// The radius, in rotor radii, inside which the wall jet's speed is held.
const JET_CORE: f64 = 1.2;
/// How the jet slows with distance.
const JET_FALL: f64 = 0.85;
/// The jet's half-thickness, a metre a metre from the impingement point.
const JET_GROWTH: f64 = 0.08;

/// What [`DownwashEmitter::blows_within`] looks further out, m, so that no rounding of its own leaves a point out.
const ROUNDING: f64 = 1e-3;

/// One rotor's published wake (§5.1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DownwashEmitter {
    /// The hub.
    pub hub: DVec3,
    /// The unit direction the slipstream leaves the disk (against the thrust, skewed by the wake angle).
    pub wake: DVec3,
    /// The rotor's radius.
    pub radius: Meters,
    /// The mean induced velocity at the disk, `v_i`.
    pub induced: MetersPerSecond,
}

impl DownwashEmitter {
    /// The slipstream's speed on its axis `s` along it, `v_i (1 + ξ / √(1 + ξ²)) e^(−s / 8R)`.
    #[must_use]
    pub fn axial_speed(&self, s: Meters) -> MetersPerSecond {
        let (r, s) = (self.radius.value(), kn_math::det::max(s.value(), 0.0));
        if r <= 0.0 {
            return MetersPerSecond::ZERO;
        }
        MetersPerSecond::new(self.induced.value() * growth(s / r) * kn_math::det::exp(-s / (DECAY_RADII * r)))
    }

    /// The wake's radius `s` along it.
    #[must_use]
    pub fn wake_radius(&self, s: Meters) -> Meters {
        let (r, s) = (self.radius.value(), kn_math::det::max(s.value(), 0.0));
        if r <= 0.0 {
            return Meters::ZERO;
        }
        let contracted = r / kn_math::det::sqrt(growth(s / r));
        Meters::new(contracted + SPREAD * kn_math::det::max(s - SPREAD_START * r, 0.0))
    }

    /// The air's velocity at `point` from the slipstream and, over ground at height `ground` (world y), its wall jet.
    #[must_use]
    pub fn velocity_at(&self, point: DVec3, ground: Meters) -> DVec3 {
        let r = self.radius.value();
        if r <= 0.0 {
            return DVec3::ZERO;
        }
        // How far the wake runs before it meets the ground; unbounded if it never turns down.
        let drop = self.hub.y - ground.value();
        let to_ground = if self.wake.y < 0.0 && drop > 0.0 { drop / -self.wake.y } else { f64::INFINITY };
        let d = point - self.hub;
        let s = d.dot(self.wake);
        let mut v = DVec3::ZERO;
        if s >= 0.0 && s <= to_ground {
            let radius = self.wake_radius(Meters::new(s)).value();
            let square = (d - self.wake * s).length_squared() / (radius * radius);
            if square < EDGE * EDGE {
                let shape = kn_math::det::exp(-square * square);
                v += self.wake * (self.axial_speed(Meters::new(s)).value() * shape);
            }
        }
        if to_ground <= JET_REACH * r {
            v += self.wall_jet(point, ground, self.hub + self.wake * to_ground);
        }
        v
    }

    /// Whether any of it may blow within `reach` of `centre`, over ground at height `ground`: where this says no,
    /// [`DownwashEmitter::velocity_at`] is nothing at every point there.
    #[must_use]
    pub fn blows_within(&self, centre: DVec3, reach: Meters, ground: Meters) -> bool {
        let (r, reach) = (self.radius.value(), reach.value() + ROUNDING);
        if r <= 0.0 {
            return false;
        }
        let drop = self.hub.y - ground.value();
        let to_ground = if self.wake.y < 0.0 && drop > 0.0 { drop / -self.wake.y } else { f64::INFINITY };
        let d = centre - self.hub;
        let s = d.dot(self.wake);
        // The wake is never wider than at the disc and what it has spread since, so its far end's width bounds it.
        let far = Meters::new(kn_math::det::max(s + reach, 0.0));
        let widest = EDGE * (r + SPREAD * far.value());
        let off = (d - self.wake * s).length();
        if s + reach >= 0.0 && s - reach <= to_ground && off - reach <= widest {
            return true;
        }
        if to_ground > JET_REACH * r {
            return false;
        }
        let foot = self.hub + self.wake * to_ground;
        let out = kn_math::det::hypot(centre.x - foot.x, centre.z - foot.z) + reach;
        centre.y - reach - ground.value() <= JET_TOP * JET_GROWTH * out && centre.y + reach >= ground.value()
    }

    /// The radial wall jet at `point` from the wake's meeting with the ground at `foot`.
    fn wall_jet(&self, point: DVec3, ground: Meters, foot: DVec3) -> DVec3 {
        let r = self.radius.value();
        let out = DVec3::new(point.x - foot.x, 0.0, point.z - foot.z);
        let r_g = kn_math::det::hypot(out.x, out.z);
        let z_g = point.y - ground.value();
        if r_g <= 0.0 || z_g < 0.0 {
            return DVec3::ZERO;
        }
        let eta = z_g / (JET_GROWTH * r_g);
        if eta > JET_TOP {
            return DVec3::ZERO;
        }
        let reach = kn_math::det::pow(r / kn_math::det::max(r_g, JET_CORE * r), JET_FALL);
        let speed = JET_PEAK * self.induced.value() * reach * verhoff(eta);
        out * (speed / r_g)
    }
}

/// The momentum-theory growth of the downwash along the wake, `1 + ξ / √(1 + ξ²)`.
fn growth(xi: f64) -> f64 {
    1.0 + xi / kn_math::det::sqrt(1.0 + xi * xi)
}

/// Verhoff's wall-jet profile, `1.48 η^(1/7) (1 − erf(0.68 η))`.
fn verhoff(eta: f64) -> f64 {
    if eta <= 0.0 {
        return 0.0;
    }
    1.48 * kn_math::det::pow(eta, 1.0 / 7.0) * (1.0 - libm::erf(0.68 * eta))
}
