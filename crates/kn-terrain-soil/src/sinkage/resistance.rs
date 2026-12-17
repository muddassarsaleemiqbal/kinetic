//! Compaction resistance: the work per metre of travel to press the soil under a plate of width `b` to sinkage `z₀`
//! (Bekker 1956; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, eq. 2.49):
//!
//! ```text
//! R_c = b · ∫₀^z₀ p(z) dz
//! ```
//!
//! On virgin ground `R_c = b (k_c/b + k_φ) z₀^(n+1) / (n + 1)`. In a rut the soil above the deepest sinkage reloads
//! along its stiff line, which is a straight segment (its area exact), and only what passes the deepest sinkage
//! yields along the virgin curve (`terrain.md` §3.3: a second pass pays far less).

use kn_units::{Meters, Newtons};

use crate::{Bekker, Reload, Rut};

/// The compaction resistance of a plate of width `width` pressed to `depth` in ground with memory `rut`.
#[must_use]
pub fn compaction_resistance(law: &Bekker, reload: &Reload, rut: &Rut, width: Meters, depth: Meters) -> Newtons {
    let (b, z0, zu) = (width.value(), depth.value(), rut.deepest.value());
    if b <= 0.0 || z0 <= 0.0 {
        return Newtons::new(0.0);
    }
    let k = law.modulus(width);
    let n1 = law.n + 1.0;
    let virgin = |a: f64, c: f64| k * (libm::pow(c, n1) - libm::pow(a, n1)) / n1;
    if zu <= 0.0 {
        return Newtons::new(b * virgin(0.0, z0));
    }
    // The reloading line p = p_u − k_u (z_u − z) is positive above its zero z_line, which may lie above the surface.
    let pu = law.pressure(width, rut.deepest).value();
    let ku = reload.slope(rut.deepest).value();
    let top = z0.min(zu);
    let line = if ku > 0.0 {
        let from = (zu - pu / ku).max(0.0);
        if top > from {
            let p = |z: f64| pu - ku * (zu - z);
            0.5 * (p(from) + p(top)) * (top - from)
        } else {
            0.0
        }
    } else {
        0.0
    };
    let yielded = if z0 > zu { virgin(zu, z0) } else { 0.0 };
    Newtons::new(b * (line + yielded))
}
