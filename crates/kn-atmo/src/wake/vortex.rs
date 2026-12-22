//! Fixed-wing wake vortices (§5.2): straight filament segments with the Burnham–Hallock core (Burnham and Hallock,
//! *Chicago Monostatic Acoustic Vortex Sensing System, Vol. IV: Wake Vortex Decay*, DOT/FAA/RD-79/103-IV, 1982),
//! `v_θ = Γ / 2π · r / (r² + r_c²)`.
//!
//! A segment's induced velocity is the Biot–Savart law for a straight finite filament (Katz and Plotkin,
//! *Low-Speed Aerodynamics*, 2nd ed. 2001, §2.11), `v = Γ / 4π · (t̂ × d) / (d² + r_c²) · (cos θ₁ − cos θ₂)`, with
//! Burnham and Hallock's core in the denominator: an endless segment gives their law exactly. The circulation decays
//! `Γ₀ e^(−age / τ)`; `Γ₀ = L / (ρ V b_eff)` with `b_eff = π b / 4` for elliptic loading (Prandtl lifting line), the
//! core starts at `0.052 b_eff` and the pair sinks at `w₀ = Γ / (2π b_eff)` (§5.2).
//!
//! In rough air it dies sooner, and all at once: that is [`super::Trail`]'s.

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Seconds};

/// The initial core radius as a share of the effective span (§5.2).
const CORE_SHARE: f64 = 0.052;

/// The swirl `r` from an endless Burnham–Hallock vortex of circulation `gamma` (m²/s) and core `core`.
#[must_use]
pub fn swirl(gamma: f64, r: Meters, core: Meters) -> MetersPerSecond {
    let (r, c) = (r.value(), core.value());
    let denominator = r * r + c * c;
    if denominator <= 0.0 {
        return MetersPerSecond::ZERO;
    }
    MetersPerSecond::new(gamma / (2.0 * core::f64::consts::PI) * r / denominator)
}

/// The spacing of an elliptically loaded wing's vortex pair, `π b / 4`.
#[must_use]
pub fn effective_span(span: Meters) -> Meters {
    Meters::new(core::f64::consts::FRAC_PI_4 * span.value())
}

/// The pair's starting circulation, `Γ₀ = L / (ρ V b_eff)`, m²/s.
#[must_use]
pub fn initial_circulation(
    lift: Newtons,
    density: KilogramsPerCubicMeter,
    speed: MetersPerSecond,
    span: Meters,
) -> f64 {
    let denominator = density.value() * speed.value() * effective_span(span).value();
    if denominator <= 0.0 { 0.0 } else { lift.value() / denominator }
}

/// The starting core radius, `0.052 b_eff`.
#[must_use]
pub fn core_radius(span: Meters) -> Meters {
    Meters::new(CORE_SHARE * effective_span(span).value())
}

/// How fast the pair sinks, `Γ / (2π b_eff)`.
#[must_use]
pub fn sink_speed(gamma: f64, span: Meters) -> MetersPerSecond {
    let b = effective_span(span).value();
    if b <= 0.0 { MetersPerSecond::ZERO } else { MetersPerSecond::new(gamma / (2.0 * core::f64::consts::PI * b)) }
}

/// One straight piece of a trailing vortex, its circulation's sense from `from` to `to` (right-handed).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VortexSegment {
    /// Where it starts.
    pub from: DVec3,
    /// Where it ends.
    pub to: DVec3,
    /// Its circulation when shed, m²/s.
    pub circulation: f64,
    /// Its core radius.
    pub core: Meters,
    /// When it was shed.
    pub born: Seconds,
    /// Its circulation's decay time.
    pub decay: Seconds,
}

impl VortexSegment {
    /// Its circulation at `now`, `Γ₀ e^(−age / τ)`.
    #[must_use]
    pub fn circulation_at(&self, now: Seconds) -> f64 {
        let (age, tau) = (det::max(now.value() - self.born.value(), 0.0), self.decay.value());
        if tau <= 0.0 { 0.0 } else { self.circulation * det::exp(-age / tau) }
    }

    /// The velocity it induces at `point` at `now`.
    #[must_use]
    pub fn velocity_at(&self, point: DVec3, now: Seconds) -> DVec3 {
        let line = self.to - self.from;
        let length = line.length();
        if length <= 0.0 {
            return DVec3::ZERO;
        }
        let t = line / length;
        let (a, b) = (point - self.from, point - self.to);
        let along = a.dot(t);
        let d = a - t * along;
        let normal = t.cross(d);
        let c = self.core.value();
        let denominator = d.length_squared() + c * c;
        let (la, lb) = (a.length(), b.length());
        if denominator <= 0.0 || la <= 0.0 || lb <= 0.0 {
            return DVec3::ZERO;
        }
        let ends = a.dot(t) / la - b.dot(t) / lb;
        normal * (self.circulation_at(now) / (4.0 * core::f64::consts::PI) * ends / denominator)
    }
}
