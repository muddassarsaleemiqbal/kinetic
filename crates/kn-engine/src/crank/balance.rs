//! The slider-crank's reciprocating inertia and the reaction on the block (Heywood 2018, §2.2; Taylor 1985, vol. 2,
//! ch. 8). With `λ = r/L` and a cylinder's angle from its own TDC `θ_k = θ − φ_k`:
//!
//! ```text
//! g(x)    = r (sin x + ½ λ sin 2x)                         (dx_piston/dθ, two-term)
//! τ_recip = −m_recip ω² g(θ_k) g'(θ_k)                     (−d(KE)/dθ of the piston at constant ω)
//! F_k     = m_recip r ω² (cos θ_k + λ cos 2θ_k) · u_k      (along the cylinder's axis u_k)
//! ```
//!
//! The step's inertia torque is the change of the pistons' kinetic energy over the step's angle, so it averages exact
//! in work. The block takes `−(τ_gas + τ_recip)` about the crank axis and the shaking forces. Writing the force in
//! the cross-plane as `y + i z`, the primary sum is `e^{iθ} P + e^{−iθ} Q`: crank counterweights cancel the part
//! turning with the crank (`Q`), the usual practice; Lanchester balance shafts, where fitted, cancel the second order
//! whole (idealised). Rocking couples along the crank are not computed.

use core::f64::consts::PI;

use kn_math::det;

use crate::spec::Cylinder;

/// The reaction on the block at an instant.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wrench {
    /// Torque about the crank axis on the block, N·m (positive with the crank's rotation).
    pub roll: f64,
    /// Lateral force, N (positive to the left bank).
    pub lateral: f64,
    /// Vertical force, N (positive up).
    pub vertical: f64,
}

/// One engine's reciprocating parts and balance.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Balance {
    /// Reciprocating mass per cylinder (piston, pin, rings and a third of the rod), kg.
    pub mass: f64,
    /// Crank radius, m.
    pub crank: f64,
    /// `r / L`.
    pub lambda: f64,
    /// Each cylinder's `(cos φ_k, sin φ_k)` (its TDC's crank angle) and axis `(sin β_k, cos β_k)`.
    phases: Vec<[f64; 4]>,
    /// The primary's residual after counterweights, `P` as `(re, im)`.
    primary: (f64, f64),
    /// The second order's `P₂` and `Q₂`, zero with balance shafts.
    second: [(f64, f64); 2],
}

impl Balance {
    /// The balance of `cylinders` with reciprocating `mass`, crank `crank`, rod `rod`, with or without balance shafts.
    #[must_use]
    pub fn new(cylinders: &[Cylinder], mass: f64, crank: f64, rod: f64, shafts: bool) -> Self {
        let phases: Vec<[f64; 4]> = cylinders
            .iter()
            .map(|c| {
                let a = (c.bank - c.throw).rem_euclid(2.0 * PI);
                let (s, co) = det::sin_cos(a);
                let (sb, cb) = det::sin_cos(c.bank);
                [co, s, sb, cb]
            })
            .collect();
        // P = ½ Σ w e^{−iα}, w = sin β + i cos β; second order with 2α.
        let sum = |order: f64, sign: f64| {
            phases.iter().fold((0.0, 0.0), |(re, im), p| {
                let (s, c) = det::sin_cos(order * det::atan2(p[1], p[0]));
                let (er, ei) = (c, sign * s);
                (re + 0.5 * (p[2] * er - p[3] * ei), im + 0.5 * (p[2] * ei + p[3] * er))
            })
        };
        let primary = sum(1.0, -1.0);
        let second = if shafts { [(0.0, 0.0); 2] } else { [sum(2.0, -1.0), sum(2.0, 1.0)] };
        Self { mass, crank, lambda: crank / rod, phases, primary, second }
    }

    /// `g(x)² ` summed over the cylinders at crank angle `theta`.
    fn energy_sum(&self, theta: f64) -> f64 {
        let (s, c) = det::sin_cos(theta);
        self.phases.iter().fold(0.0, |acc, p| {
            // sin and cos of θ − φ_k.
            let sk = s * p[0] - c * p[1];
            let ck = c * p[0] + s * p[1];
            let g = self.crank * (sk + self.lambda * sk * ck);
            acc + g * g
        })
    }

    /// The pistons' kinetic energy at `theta` and crank speed `omega`, J.
    #[must_use]
    pub fn kinetic(&self, theta: f64, omega: f64) -> f64 {
        0.5 * self.mass * omega * omega * self.energy_sum(theta)
    }

    /// The pistons' inertia torque on the crank averaged over `[theta0, theta1]` at `omega`, N·m.
    #[must_use]
    pub fn torque(&self, theta0: f64, theta1: f64, omega: f64) -> f64 {
        let d = theta1 - theta0;
        if d.abs() < 1e-9 {
            let h = 1e-6;
            return -(self.kinetic(theta0 + h, omega) - self.kinetic(theta0 - h, omega)) / (2.0 * h);
        }
        -(self.kinetic(theta1, omega) - self.kinetic(theta0, omega)) / d
    }

    /// The shaking force on the block at `theta` and `omega`, `(lateral, vertical)`, N.
    #[must_use]
    pub fn shaking(&self, theta: f64, omega: f64) -> (f64, f64) {
        let k = self.mass * self.crank * omega * omega;
        let (s1, c1) = det::sin_cos(theta);
        let (s2, c2) = (2.0 * s1 * c1, c1 * c1 - s1 * s1);
        let (p, [p2, q2]) = (self.primary, self.second);
        let re = p.0 * c1 - p.1 * s1 + self.lambda * (p2.0 * c2 - p2.1 * s2 + q2.0 * c2 + q2.1 * s2);
        let im = p.0 * s1 + p.1 * c1 + self.lambda * (p2.0 * s2 + p2.1 * c2 - q2.0 * s2 + q2.1 * c2);
        (k * re, k * im)
    }

    /// The block's reaction at `theta`, `omega`, with the cylinders' gas torque `gas` (N·m) on the crank there.
    #[must_use]
    pub fn reaction(&self, theta: f64, omega: f64, gas: f64) -> Wrench {
        let (lateral, vertical) = self.shaking(theta, omega);
        Wrench { roll: -(gas + self.torque(theta, theta, omega)), lateral, vertical }
    }
}
