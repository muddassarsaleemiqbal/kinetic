//! The brush's inverse: the slip that carries a given force, and its slope (`docs/research/spikes/tyre-RESULTS.md`:
//! the series row is linearised with the inverse's Newton slope at the last solved force, not the secant).
//!
//! With the sliding friction at the static (`μ_s = μ_0`), the force is `F_i = μ_i F_z (ψ_i / ψ) (1 − (1 − ψ)³)`, so
//! with `φ_i = F_i / (μ_i F_z)` and `r = |φ|`:
//!
//! ```text
//! ψ = 1 − ∛(1 − r),   ψ̂ = φ̂,   σ_i = (3 μ_i F_z / C_i) · g(r) φ_i,   g(r) = ψ(r) / r
//! ∂σ_i / ∂F_j = (3 μ_i F_z / C_i) / (μ_j F_z) · (g δ_ij + g′(r) φ_i φ_j / r)
//! ```
//!
//! closed form, never divided by speed. A force at or past the friction ellipse is taken at `r = 1 − 10⁻⁴`, where the
//! slope is steep but finite: the row it builds is then nearly a pure tread damper, and its bound holds the force.

use kn_units::{Meters, Newtons};

use super::{Brush, Slip};

/// The largest `r = |φ|` the inverse reads: past it the slope is taken as there.
const R_MAX: f64 = 1.0 - 1e-4;

/// Below this `r`, `g` and `g′` come from their series (cancellation in `ψ / r` otherwise).
const R_SERIES: f64 = 1e-3;

/// `(g(r), g′(r))`, `g = (1 − ∛(1 − r)) / r`.
fn g(r: f64) -> (f64, f64) {
    if r < R_SERIES {
        // (1 − r)^(1/3) = 1 − r/3 − r²/9 − 5 r³/81 − 10 r⁴/243 − …
        let g = 1.0 / 3.0 + r / 9.0 + 5.0 * r * r / 81.0 + 10.0 * r * r * r / 243.0;
        let dg = 1.0 / 9.0 + 10.0 * r / 81.0 + 30.0 * r * r / 243.0;
        return (g, dg);
    }
    let c = libm::cbrt(1.0 - r);
    let psi = 1.0 - c;
    let dpsi = 1.0 / (3.0 * c * c);
    (psi / r, (dpsi * r - psi) / (r * r))
}

impl Brush {
    /// `φ = F / (μ F_z)` per axis and the gains `3 μ_i F_z / C_i`, or `None` where the brush carries nothing.
    fn normalise(&self, force: [Newtons; 2], load: Newtons) -> Option<([f64; 2], [f64; 2], f64)> {
        let fz = load.value();
        let [mx, my] = self.friction;
        let (ck, ca) = (self.slip_stiffness.value(), self.cornering_stiffness.value());
        if !(fz > 0.0 && mx > 0.0 && my > 0.0 && ck > 0.0 && ca > 0.0) {
            return None;
        }
        let phi = [force[0].value() / (mx * fz), force[1].value() / (my * fz)];
        let gain = [3.0 * mx * fz / ck, 3.0 * my * fz / ca];
        Some((phi, gain, fz))
    }

    /// The slip whose brush force, sliding at the static friction, is `force` under `load`. A force on or past the
    /// friction ellipse reads the slip at `r = 1 − 10⁻⁴` in its direction.
    #[must_use]
    pub fn slip_for(&self, force: [Newtons; 2], load: Newtons) -> Slip {
        let Some((phi, gain, _)) = self.normalise(force, load) else {
            return Slip::ZERO;
        };
        let r = libm::hypot(phi[0], phi[1]);
        if !r.is_finite() {
            return Slip::ZERO;
        }
        let scale = if r > R_MAX { R_MAX / r } else { 1.0 };
        let (gr, _) = g(r.min(R_MAX));
        Slip { x: gain[0] * gr * phi[0] * scale, y: gain[1] * gr * phi[1] * scale }
    }

    /// The secant `σ_i / F_i` of [`Self::slip_for`] per axis at `force` under `load`, per newton: `3 g(r) / C_i`, so
    /// `1 / C_i` at no force. The series row's tread damper is `C_sec / V_r` with this secant, not the tangent, so the
    /// relaxation length `C_sec / k_c` shrinks as the slip grows, as measured tyres' does (`tyres.md` §2.4; Pacejka,
    /// *Tire and Vehicle Dynamics*, 3rd ed., 2012, §7.2.2). A force at or past the friction ellipse is read at
    /// `r = 1 − 10⁻⁴`, as [`Self::slip_for`] reads it. Zero where the brush carries nothing.
    #[must_use]
    pub fn secant(&self, force: [Newtons; 2], load: Newtons) -> [f64; 2] {
        let Some((phi, gain, fz)) = self.normalise(force, load) else {
            return [0.0; 2];
        };
        let r = libm::hypot(phi[0], phi[1]);
        if !r.is_finite() {
            return [0.0; 2];
        }
        let (gr, _) = g(r.min(R_MAX));
        let [mx, my] = self.friction;
        [gain[0] * gr / (mx * fz), gain[1] * gr / (my * fz)]
    }

    /// How far behind the patch's middle the ground's sideways force `force` on it comes in under `load`, its sliding
    /// friction at `ratio = μ_s / μ_0` of the static: the pneumatic trail `t = (a / 3) (1 − ψ)³ / (1 − ψ + ψ² / 3)`
    /// (Pacejka 2012, eq. 3.47), a third of the half-length at no slip and nothing once the whole patch slides.
    #[must_use]
    pub fn trail(&self, force: [Newtons; 2], load: Newtons, ratio: f64) -> Meters {
        let whole = force.map(|f| Newtons::new(f.value() / ratio.max(1e-3)));
        let [px, py] = self.psi(self.slip_for(whole, load), load);
        let psi = libm::hypot(px, py).min(1.0);
        let stuck = 1.0 - psi;
        Meters::new(self.half_length.value() / 3.0 * stuck * stuck * stuck / (stuck + psi * psi / 3.0))
    }

    /// The slope `∂σ / ∂F` of [`Self::slip_for`] at `force` under `load`, per newton: symmetric up to the axes' gains,
    /// positive definite. At no force it is `diag(1 / C_κ, 1 / C_α)`.
    #[must_use]
    pub fn slip_slope(&self, force: [Newtons; 2], load: Newtons) -> [[f64; 2]; 2] {
        let Some((phi, gain, fz)) = self.normalise(force, load) else {
            return [[0.0; 2]; 2];
        };
        let r0 = libm::hypot(phi[0], phi[1]);
        if !r0.is_finite() {
            return [[0.0; 2]; 2];
        }
        let phi = if r0 > R_MAX { [phi[0] * R_MAX / r0, phi[1] * R_MAX / r0] } else { phi };
        let r = r0.min(R_MAX);
        let (gr, dg) = g(r);
        // φ_i φ_j / r, finite as r → 0.
        let outer = |i: f64, j: f64| if r > 0.0 { dg * i * j / r } else { 0.0 };
        let [mx, my] = self.friction;
        let col = [1.0 / (mx * fz), 1.0 / (my * fz)];
        [
            [gain[0] * col[0] * (gr + outer(phi[0], phi[0])), gain[0] * col[1] * outer(phi[0], phi[1])],
            [gain[1] * col[0] * outer(phi[1], phi[0]), gain[1] * col[1] * (gr + outer(phi[1], phi[1]))],
        ]
    }
}
