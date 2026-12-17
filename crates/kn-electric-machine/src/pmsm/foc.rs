//! The current a field-oriented controller sets each step: the steady optimal locus under the current and voltage
//! limits (`machines-electric.md` §5.2).
//!
//! The inverter's current limit is a circle, `i_d² + i_q² ≤ I_max²`; its voltage limit, the stator's resistance
//! neglected, an ellipse, `(L_d i_d + ψ_f)² + (L_q i_q)² ≤ (V_max / ω_e)²` (Morimoto, Takeda, Hirasa & Taniguchi,
//! "Expansion of operating limits for permanent magnet motor by current vector control considering inverter
//! capacity", *IEEE Trans. Ind. Appl.* 26(5), 1990; Morimoto, Sanada & Takeda, *IEEE Trans. Ind. Appl.* 30(4), 1994).
//! - **Maximum torque per ampere**, in closed form: `i_d = (ψ_f − √(ψ_f² + 8 (L_q − L_d)² I_s²)) / (4 (L_q − L_d))`.
//!   (`machines-electric.md` §5.2 writes `L_d − L_q` in both places, which puts an interior PM's `i_d` on the positive,
//!   magnetising side; corrected, §200.)
//! - **The envelope** (most torque at a speed): MTPA at the current limit while it is inside the ellipse; else the
//!   ellipse's most torque (maximum torque per volt, in closed form) where that needs less than the current limit;
//!   else the circle's crossing with the ellipse, found by bisection along the circle, on which the voltage falls
//!   monotonically as the current turns toward `−d`.
//! - **A demand** below the envelope takes the MTPA current for it while that is inside the ellipse; else the point of
//!   its constant-torque curve where it meets the ellipse, found by bisection between the MTPA point and the
//!   envelope's `i_d`, across which the curve crosses the ellipse once. Regeneration mirrors `i_q`.
//!
//! Every search is a fixed count of bisections, so a result is the same on every machine.

use super::{PmsmParams, Point};

/// Bisections: each halves the interval; 60 reach the last bit of a double from any of these intervals.
const HALVINGS: u32 = 60;

/// A field-oriented controller's locus.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Foc {
    params: PmsmParams,
}

impl Foc {
    /// The locus for `params`.
    #[must_use]
    pub fn new(params: PmsmParams) -> Self {
        Self { params }
    }

    /// Its machine.
    #[must_use]
    pub fn params(&self) -> &PmsmParams {
        &self.params
    }

    fn inductances(&self) -> (f64, f64) {
        (self.params.ld.value(), self.params.lq.value())
    }

    /// The voltage limit's left side, `(L_d i_d + ψ)² + (L_q i_q)²`: the flux linkage's square.
    fn linkage(&self, i: Point, psi: f64) -> f64 {
        let (ld, lq) = self.inductances();
        let d = ld * i.id + psi;
        let q = lq * i.iq;
        d * d + q * q
    }

    /// The MTPA current of magnitude `is` (`i_q ≥ 0`).
    #[must_use]
    pub fn mtpa(&self, is: f64, psi: f64) -> Point {
        let (ld, lq) = self.inductances();
        let dl = lq - ld;
        let id = if dl.abs() <= 1e-12 * kn_math::det::max(ld.abs(), lq.abs()) {
            0.0
        } else {
            (psi - kn_math::det::sqrt(psi * psi + 8.0 * dl * dl * is * is)) / (4.0 * dl)
        };
        Point { id, iq: kn_math::det::sqrt(kn_math::det::max(is * is - id * id, 0.0)) }
    }

    /// The electrical base speed: where MTPA at the current limit meets the voltage limit `vmax` (phase peak).
    #[must_use]
    pub fn base_speed(&self, vmax: f64, psi: f64) -> f64 {
        let m = self.mtpa(self.params.current.value(), psi);
        vmax / kn_math::det::max(kn_math::det::sqrt(self.linkage(m, psi)), 1e-12)
    }

    /// The point of the voltage ellipse of radius `rho` (`V_max/ω_e`) that gives the most torque.
    fn mtpv(&self, rho: f64, psi: f64) -> Point {
        let (ld, lq) = self.inductances();
        // On the ellipse, `L_d i_d + ψ = ρ cos φ` and `L_q i_q = ρ sin φ`, so the torque goes as `sin φ (B − C cos φ)`
        // with `B = ψ L_q/L_d` and `C = (L_q − L_d) ρ/L_d`; it is stationary where `2C cos²φ − B cos φ − C = 0`.
        let b = psi * lq / ld;
        let c = (lq - ld) * rho / ld;
        let at = |cos: f64| {
            let cos = kn_math::det::clamp(cos, -1.0, 1.0);
            let sin = kn_math::det::sqrt(kn_math::det::max(1.0 - cos * cos, 0.0));
            Point { id: (rho * cos - psi) / ld, iq: rho * sin / lq }
        };
        if c.abs() <= 1e-12 * b.abs() {
            return at(0.0);
        }
        let root = kn_math::det::sqrt(b * b + 8.0 * c * c);
        let (one, two) = (at((b + root) / (4.0 * c)), at((b - root) / (4.0 * c)));
        if self.params.torque(one, psi) >= self.params.torque(two, psi) { one } else { two }
    }

    /// The most torque at electrical speed `we` under voltage limit `vmax` (phase peak), with magnet flux `psi`.
    #[must_use]
    pub fn envelope(&self, we: f64, vmax: f64, psi: f64) -> Point {
        let limit = self.params.current.value();
        let m = self.mtpa(limit, psi);
        let rho = vp_radius(we, vmax);
        if self.linkage(m, psi) <= rho * rho {
            return m;
        }
        let v = self.mtpv(rho, psi);
        if v.magnitude() <= limit && v.iq >= 0.0 {
            return v;
        }
        // Along the circle from MTPA toward `−d`, `i_d = −I sin β`, `i_q = I cos β`, the linkage falls.
        let on = |beta: f64| Point { id: -limit * kn_math::det::sin(beta), iq: limit * kn_math::det::cos(beta) };
        let half = core::f64::consts::FRAC_PI_2;
        if self.linkage(on(half), psi) > rho * rho {
            // Past its speed range: no current within the limit holds the voltage.
            return Point { id: -limit, iq: 0.0 };
        }
        let (mut lo, mut hi) = (kn_math::det::atan2(-m.id, m.iq), half);
        for _ in 0..HALVINGS {
            let mid = 0.5 * (lo + hi);
            if self.linkage(on(mid), psi) > rho * rho {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        on(hi)
    }

    /// The current for `torque` at electrical speed `we` under voltage limit `vmax` (phase peak), with magnet flux
    /// `psi`: the least current that gives it, or the envelope where it asks more.
    #[must_use]
    pub fn command(&self, torque: f64, we: f64, vmax: f64, psi: f64) -> Point {
        let sign = if torque < 0.0 { -1.0 } else { 1.0 };
        let want = torque.abs();
        let env = self.envelope(we, vmax, psi);
        let p = &self.params;
        let mirror = |i: Point| Point { id: i.id, iq: sign * i.iq };
        if want >= p.torque(env, psi) {
            return mirror(env);
        }
        let (mut lo, mut hi) = (0.0, p.current.value());
        for _ in 0..HALVINGS {
            let mid = 0.5 * (lo + hi);
            if p.torque(self.mtpa(mid, psi), psi) < want {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let m = self.mtpa(hi, psi);
        let rho = vp_radius(we, vmax);
        if self.linkage(m, psi) <= rho * rho {
            return mirror(m);
        }
        // Along the constant-torque curve from MTPA toward the envelope's `i_d`, the linkage crosses `ρ²` once.
        let (ld, lq) = self.inductances();
        let along = |id: f64| {
            let lever = 1.5 * f64::from(p.pole_pairs) * kn_math::det::max(psi + (ld - lq) * id, 1e-12);
            Point { id, iq: want / lever }
        };
        let (mut near, mut far) = (m.id, env.id);
        for _ in 0..HALVINGS {
            let mid = 0.5 * (near + far);
            if self.linkage(along(mid), psi) > rho * rho {
                near = mid;
            } else {
                far = mid;
            }
        }
        mirror(along(far))
    }
}

/// The voltage ellipse's radius, `V_max / |ω_e|`.
fn vp_radius(we: f64, vmax: f64) -> f64 {
    vmax / kn_math::det::max(we.abs(), 1e-12)
}
