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
//! turning with the crank (`Q`), the usual practice.
//!
//! **Rocking couples.** Cylinders whose forces cancel still push at different places along the crank. With a cylinder
//! at `a_k` along it (its place in bore spacings times the spacing), the couple on the block is `Σ a_k x × F_k`, `x`
//! the crank's axis: `Σ a_k F_kz` nodding the engine about its lateral axis and `−Σ a_k F_ky` swinging it about the
//! vertical. The sums are the forces' own with `a_k` as weights, in the same two orders, and the counterweights
//! cancel the crank-turning half of the primary couple as they do of the force. An inline three is left half its
//! `√3 m r ω² s`; an inline four or six and a cross-plane V8 none. A vee's facing cylinders are taken abreast and a
//! flat engine's opposed ones in line, their offset by a rod's width left out.
//!
//! **Balance shafts**, where fitted, cancel what a layout leaves of what such shafts are fitted for: the second-order
//! force (Lanchester's pair, an inline four's) and the primary couple (a single shaft against the crank, an inline
//! three's or a V6's), whole (idealised).
//!
//! **Over a step** the block takes each order's mean over the step's angle, `sin(n Δ/2) / (n Δ/2)` of its value
//! midway: its exact impulse. An inline four's second order passes 120 Hz, half the step's rate, at 3,600 rpm, and
//! read at an instant a step it folded back to a slow or steady push of thousands of newtons near 7,200 rpm.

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
    /// The rocking couple about the lateral axis (positive about the axis that points to the left bank), N·m.
    pub pitch: f64,
    /// The rocking couple about the vertical axis, up, N·m.
    pub yaw: f64,
}

/// An order's two turning parts, `P` (against the crank) and `Q` (with it), each `(re, im)` with `re` lateral and
/// `im` vertical.
type Turning = [(f64, f64); 2];

/// The unbalanced sums of the pistons' forces, over `m r ω²`: the primary's `[P, Q]` and the second order's (to be
/// multiplied by `λ`).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Shaking {
    primary: Turning,
    second: Turning,
}

impl Shaking {
    /// The sum's `(lateral, vertical)` averaged over the crank angles `mid ± half`.
    fn mean(&self, lambda: f64, mid: f64, half: f64) -> (f64, f64) {
        let order = |[p, q]: Turning, n: f64| {
            let (s, c) = det::sin_cos(n * mid);
            let x = n * half;
            let share = if x.abs() < 1e-6 { 1.0 } else { det::sin_cos(x).0 / x };
            let re = p.0 * c - p.1 * s + q.0 * c + q.1 * s;
            let im = p.0 * s + p.1 * c - q.0 * s + q.1 * c;
            (share * re, share * im)
        };
        let (first, second) = (order(self.primary, 1.0), order(self.second, 2.0));
        (first.0 + lambda * second.0, first.1 + lambda * second.1)
    }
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
    /// The forces left after the counterweights and any balance shafts.
    force: Shaking,
    /// The couples left, in the same form, m: each force weighted by its cylinder's place along the crank.
    couple: Shaking,
}

impl Balance {
    /// The balance of `cylinders`, `spacing` (m) apart along the crank, with reciprocating `mass`, crank `crank`, rod
    /// `rod`, with or without balance shafts.
    #[must_use]
    pub fn new(cylinders: &[Cylinder], mass: f64, [crank, rod, spacing]: [f64; 3], shafts: bool) -> Self {
        let phases: Vec<[f64; 4]> = cylinders
            .iter()
            .map(|c| {
                let a = (c.bank - c.throw).rem_euclid(2.0 * PI);
                let (s, co) = det::sin_cos(a);
                let (sb, cb) = det::sin_cos(c.bank);
                [co, s, sb, cb]
            })
            .collect();
        // P = ½ Σ g w e^{−iα}, w = sin β + i cos β, g the cylinder's weight in the sum; second order with 2α.
        let sum = |weights: &dyn Fn(&Cylinder) -> f64, order: f64, sign: f64| {
            phases.iter().zip(cylinders).fold((0.0, 0.0), |(re, im), (p, cylinder)| {
                let (s, c) = det::sin_cos(order * det::atan2(p[1], p[0]));
                let (er, ei) = (c, sign * s);
                let g = 0.5 * weights(cylinder);
                (re + g * (p[2] * er - p[3] * ei), im + g * (p[2] * ei + p[3] * er))
            })
        };
        let none = [(0.0, 0.0); 2];
        let left = |weights: &dyn Fn(&Cylinder) -> f64| Shaking {
            primary: [sum(weights, 1.0, -1.0), (0.0, 0.0)],
            second: [sum(weights, 2.0, -1.0), sum(weights, 2.0, 1.0)],
        };
        let (mut force, mut couple) = (left(&|_| 1.0), left(&|c| c.axial * spacing));
        if shafts {
            force.second = none;
            couple.primary = none;
        }
        Self { mass, crank, lambda: crank / rod, phases, force, couple }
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
        let (y, z) = self.force.mean(self.lambda, theta, 0.0);
        (k * y, k * z)
    }

    /// The block's mean reaction over the crank angles `[theta0, theta1]` at `omega`, with the cylinders' mean gas
    /// torque `gas` (N·m) on the crank there.
    #[must_use]
    pub fn reaction(&self, theta0: f64, theta1: f64, omega: f64, gas: f64) -> Wrench {
        let k = self.mass * self.crank * omega * omega;
        let (mid, half) = (0.5 * (theta0 + theta1), 0.5 * (theta1 - theta0));
        let (lateral, vertical) = self.force.mean(self.lambda, mid, half);
        let (along_y, along_z) = self.couple.mean(self.lambda, mid, half);
        Wrench {
            roll: -(gas + self.torque(theta0, theta1, omega)),
            lateral: k * lateral,
            vertical: k * vertical,
            pitch: k * along_z,
            yaw: -k * along_y,
        }
    }
}
