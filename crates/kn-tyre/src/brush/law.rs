//! The brush's forces and aligning moment in closed form (`tyres.md` §2.3).
//!
//! With `C_κ`, `C_α` the slip and cornering stiffnesses, `μ_x`, `μ_y` the static friction along and across, `F_z` the
//! load and `a` the patch's half-length, under the parabolic pressure `q_z(x) = 3 F_z / (4 a) · (1 − x² / a²)`:
//!
//! ```text
//! ψ_x = C_κ σ_x / (3 μ_x F_z),   ψ_y = C_α σ_y / (3 μ_y F_z),   ψ = |(ψ_x, ψ_y)|
//! adhesion  F_adh = (C_κ σ_x, C_α σ_y) (1 − ψ)²                                  (zero for ψ ≥ 1)
//! sliding   F_sl  = (μ_s / μ_0) F_z (3 ψ² − 2 ψ³) (μ_x ψ_x / ψ, μ_y ψ_y / ψ)        (f_sl = 1 for ψ ≥ 1)
//! moment    M_adh = C_α σ_y (a / 3) (1 − ψ)² (4 ψ − 1)
//!           M_sl  = −3 (μ_s / μ_0) μ_y F_z a ψ² (1 − ψ)² (ψ_y / ψ)                  (both zero for ψ ≥ 1)
//! ```
//!
//! The bristle adheres from the leading edge `+a` back to `x_t = a (2 ψ − 1)`, where its stress, normalised by each
//! axis's friction, meets the pressure, and slides behind it along the normalised slip `ψ̂`, each axis scaled by its
//! own friction (Svendenius 2007, §3.3), so pure sliding saturates at `μ_y F_z` across and `μ_x F_z` along. In the
//! isotropic limit the force is `μ F_z (3 ψ − 3 ψ² + ψ³)` (Pacejka 2012, eq. 3.11) and the moment
//! `−μ F_z a ψ_y (1 − ψ)³` (eq. 3.39); the moment is the integral of `x q_y(x)`, so its initial trail is `a / 3`.

use kn_units::{Meters, NewtonMeters, Newtons};

use super::Slip;

/// The brush at one load, pressure and temperature: its stiffnesses, its static friction and its patch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Brush {
    /// The longitudinal slip stiffness `C_κ`: force per unit slip.
    pub slip_stiffness: Newtons,
    /// The cornering stiffness `C_α`: force per unit `tan α`.
    pub cornering_stiffness: Newtons,
    /// The static (peak) friction `(μ_x, μ_y)`, along and across.
    pub friction: [f64; 2],
    /// The patch's half-length `a`.
    pub half_length: Meters,
}

/// What the brush gives at one slip.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BrushForce {
    /// The force on the wheel from the ground, along and across (`+y` left).
    pub force: [Newtons; 2],
    /// Its adhesion part.
    pub adhesion: [Newtons; 2],
    /// Its sliding part.
    pub sliding: [Newtons; 2],
    /// The aligning moment about the patch normal: the brush's own, without scrub, camber or residual terms.
    pub aligning: NewtonMeters,
    /// The normalised slip `ψ`.
    pub psi: f64,
    /// The share of the patch sliding, `f_sl = 3 ψ² − 2 ψ³`.
    pub sliding_share: f64,
}

impl Brush {
    /// The normalised slip `(ψ_x, ψ_y)` under load `load`: zero where the load, a stiffness or a friction is not
    /// positive.
    #[must_use]
    pub fn psi(&self, slip: Slip, load: Newtons) -> [f64; 2] {
        let fz = load.value();
        let [mx, my] = self.friction;
        let (ck, ca) = (self.slip_stiffness.value(), self.cornering_stiffness.value());
        if !(fz > 0.0 && mx > 0.0 && my > 0.0 && ck > 0.0 && ca > 0.0) {
            return [0.0; 2];
        }
        [ck * slip.x / (3.0 * mx * fz), ca * slip.y / (3.0 * my * fz)]
    }

    /// The forces and aligning moment at slip `slip` under load `load`, the sliding friction at `ratio = μ_s / μ_0`
    /// of the static ([`super::Savkoor::ratio`]).
    #[must_use]
    pub fn force(&self, slip: Slip, load: Newtons, ratio: f64) -> BrushForce {
        let [px, py] = self.psi(slip, load);
        let psi = libm::hypot(px, py);
        if !(psi > 0.0 && psi.is_finite()) {
            return BrushForce::default();
        }
        let fz = load.value();
        let a = self.half_length.value().max(0.0);
        let [mx, my] = self.friction;
        let (ux, uy) = (px / psi, py / psi);
        let (adh, sl_share, m_adh, m_sl) = if psi < 1.0 {
            let k = (1.0 - psi) * (1.0 - psi);
            let fy = self.cornering_stiffness.value() * slip.y;
            let adh = [self.slip_stiffness.value() * slip.x * k, fy * k];
            let m_adh = fy * (a / 3.0) * k * (4.0 * psi - 1.0);
            let m_sl = -3.0 * ratio * my * fz * a * psi * psi * k * uy;
            (adh, psi * psi * (3.0 - 2.0 * psi), m_adh, m_sl)
        } else {
            ([0.0; 2], 1.0, 0.0, 0.0)
        };
        let sliding = [ratio * fz * sl_share * mx * ux, ratio * fz * sl_share * my * uy];
        BrushForce {
            force: [Newtons::new(adh[0] + sliding[0]), Newtons::new(adh[1] + sliding[1])],
            adhesion: adh.map(Newtons::new),
            sliding: sliding.map(Newtons::new),
            aligning: NewtonMeters::new(m_adh + m_sl),
            psi,
            sliding_share: sl_share,
        }
    }

    /// The breakaway point `x_t = a (2 ψ − 1)`, from the patch's centre (`+a` the leading edge): `−a` in full
    /// adhesion, `+a` in full sliding.
    #[must_use]
    pub fn breakaway(&self, psi: f64) -> Meters {
        let a = self.half_length.value();
        Meters::new(a * (2.0 * psi.clamp(0.0, 1.0) - 1.0))
    }

    /// The pressure `q_z(x) = 3 F_z / (4 a) · (1 − x² / a²)` at `x` from the patch's centre, under load `load`: the
    /// parabola of Pacejka 2012, §3.2. Zero outside the patch.
    #[must_use]
    pub fn pressure(&self, x: Meters, load: Newtons) -> f64 {
        let a = self.half_length.value();
        let x = x.value();
        if a.is_nan() || a <= 0.0 || x.abs() >= a {
            return 0.0;
        }
        3.0 * load.value().max(0.0) / (4.0 * a) * (1.0 - x * x / (a * a))
    }
}
