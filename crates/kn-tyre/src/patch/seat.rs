//! Where a tyre's load enters its rim. The beads press on their seats all round by the air, and the road's load comes
//! in over the arc nearest the road: about the line from the centre to the patch its share per angle falls as
//!
//! ```text
//! w(θ) ∝ cos(π θ / 2θ₀)        |θ| ≤ θ₀ = 40°
//! ```
//!
//! (Stearns, Srivatsan, Gao & Lam, "Understanding the influence of pressure and radial loads on stress and displacement
//! response of a rotating body: the automobile wheel", *International Journal of Rotating Machinery*, 2006, eq. 2, `θ₀`
//! read from the strain round a loaded wheel's flange). The air's even pressure holds itself and loads no body.

use core::f64::consts::FRAC_PI_2;

use kn_units::Radians;

/// The arc's half angle `θ₀`: 40°.
pub const HALF_ARC: Radians = Radians::new(40.0 * core::f64::consts::PI / 180.0);

/// The arc cut into `N` equal parts: each part's middle angle from the line to the patch, and its share of the load
/// (the part's integral of `w`, `½ (sin(π b / 2θ₀) − sin(π a / 2θ₀))`), which sum to 1.
#[must_use]
pub fn seat<const N: usize>() -> [(Radians, f64); N] {
    // Each edge as a share of the half arc, −1 to 1.
    let parts = f64::from(u32::try_from(N.max(1)).unwrap_or(u32::MAX));
    let mut edge = 0.0;
    [(); N].map(|()| {
        let a = 2.0 * edge / parts - 1.0;
        edge += 1.0;
        let b = 2.0 * edge / parts - 1.0;
        let share = 0.5 * (libm::sin(FRAC_PI_2 * b) - libm::sin(FRAC_PI_2 * a));
        (Radians::new(0.5 * (a + b) * HALF_ARC.value()), share)
    })
}
