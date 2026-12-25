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
//!   `1.45 v_i (R / max(r, 1.2 R))^0.85 f(z / δ)`, `δ = 0.08 r`,
//!   lost in the air about it from 20 to 40 R out (`docs/decisions.md` §1546), with Verhoff's profile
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
/// How far out, in its own radii, the slipstream is still counted: `e^(−16)` of it is left there, a ten-millionth.
const EDGE: f64 = 2.0;
/// How far along, in the disc's radii, it is still counted: `2 e^(−10)` of the induced speed is left there, a millimetre a second.
const END: f64 = 80.0;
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
/// Where the jet begins to be lost in the air about it and where nothing is left of it, in rotor radii from the wake's foot: estimates. The law was
/// measured near the rotor and falls so slowly that by itself a hovering machine would stir the air of a whole coast, 0.3 m/s a kilometre off.
const JET_LOST: [f64; 2] = [20.0, 40.0];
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
        if s >= 0.0 && s <= kn_math::det::min(to_ground, END * r) {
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
        let (d, down) = (centre - self.hub, -self.wake.y);
        let drop = self.hub.y - ground.value();
        // How far the wake runs before it meets the ground: only for the few near enough across it.
        let to_ground = || if down > 0.0 && drop > 0.0 { drop / down } else { f64::INFINITY };
        let s = d.dot(self.wake);
        if s + reach >= 0.0 {
            // The wake is never wider than at the disc and what it has spread since, so its far end's width bounds it.
            let widest = EDGE * (r + SPREAD * (s + reach)) + reach;
            if (d - self.wake * s).length_squared() <= widest * widest
                && s - reach <= END * r
                && s - reach <= to_ground()
            {
                return true;
            }
        }
        if down <= 0.0 || drop > JET_REACH * r * down + ROUNDING || to_ground() > JET_REACH * r {
            return false;
        }
        let foot = self.hub + self.wake * to_ground();
        let away = kn_math::det::hypot(centre.x - foot.x, centre.z - foot.z);
        let out = away + reach;
        away - reach <= JET_LOST[1] * r
            && centre.y - reach - ground.value() <= JET_TOP * JET_GROWTH * out
            && centre.y + reach >= ground.value()
    }

    /// The lowest and the highest corner of a box that holds every place it may blow at, over any ground.
    #[must_use]
    pub fn extent(&self) -> [DVec3; 2] {
        let r = kn_math::det::max(self.radius.value(), 0.0);
        let end = self.hub + self.wake * (END * r);
        let wide = DVec3::splat(EDGE * (r + SPREAD * END * r) + ROUNDING);
        let (mut low, mut high) = (self.hub.min(end) - wide, self.hub.max(end) + wide);
        if self.wake.y < 0.0 {
            // The jet, from a foot no farther off than the wake makes one.
            let out = (JET_REACH + JET_LOST[1]) * r + ROUNDING;
            low = low.min(self.hub - DVec3::new(out, JET_REACH * r + ROUNDING, out));
            high = high.max(self.hub + DVec3::new(out, JET_TOP * JET_GROWTH * JET_LOST[1] * r + ROUNDING, out));
        }
        [low, high]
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
        let [from, to] = JET_LOST.map(|k| k * r);
        if eta > JET_TOP || r_g >= to {
            return DVec3::ZERO;
        }
        let reach = kn_math::det::pow(r / kn_math::det::max(r_g, JET_CORE * r), JET_FALL);
        let left = kn_math::det::min((to - r_g) / (to - from), 1.0);
        let speed = JET_PEAK * self.induced.value() * reach * left * verhoff(eta);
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
