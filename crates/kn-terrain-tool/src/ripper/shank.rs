//! The forces on a narrow shank by Godwin and Spoor's two-zone failure (Godwin and Spoor, "Soil failure with narrow
//! tines", *J. Agric. Eng. Res.* 22(3):213–228, 1977; `terrain.md` §4.2 C).
//!
//! Above the critical depth `d_c` the soil fails forward and up to the surface as a wedge with crescents at its sides
//! (here [`crate::cut`]: McKyes and Ali's crescents with Swick and Perumpral's speed term, the tine's own `H` and `V`).
//! Below it the soil cannot lift, and flows sideways round the shank in the horizontal plane, a deep bearing failure
//! against the shank's face at the soil's at-rest stress `p₀ = K₀ γ z` with `K₀ = 1 − sin φ` (Jaky; their eqs. 14–16):
//!
//! ```text
//! Q   = w c N'_c (d − d_c) + ½ K₀ γ w N'_q (d² − d_c²)
//! D   = H(d_c) + Q,   V = V(d_c)
//! ```
//!
//! `d_c` is where `D` is least (their procedure (a)); where that is the working depth, all the soil fails as a
//! crescent. The lateral factors are Meyerhof's for a deep strip footing ("The ultimate bearing capacity of
//! foundations", *Géotechnique* 2(4):301–332, 1951), which Godwin and Spoor use:
//!
//! ```text
//! N'_q = (1 + sin φ) e^(2θ tan φ) / (1 − sin φ sin(2η + φ)),   N'_c = (N'_q − 1) cot φ,   θ = 3π/4 + η − φ/2
//! ```
//!
//! with the equivalent free surface at `η = 90°` to the face, the shank's own side, along which the soil flows past to
//! the void behind it. In a soil without friction this gives `N'_c = 1 + 5π/2 = 8.85`, the lateral resistance of a
//! long pile in clay (`9 c`, Broms, "Lateral resistance of piles in cohesive soils", *J. Soil Mech. Found. Div.*
//! 90(SM2), 1964), which `docs/decisions.md` §147 takes as the check on the choice of `η`.

use kn_units::{Meters, Newtons, Radians};

use crate::cutting::{Tool, cut, least};

/// The shallowest critical depth tried, as a share of the working depth: the crescent's equation needs a depth.
const SHALLOWEST: f64 = 1e-3;

/// The forces on a shank.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RipForce {
    /// The critical depth `d_c`: the crescent fails above it, the soil flows round below it.
    pub critical: Meters,
    /// The draft `D`, against the direction of travel.
    pub draft: Newtons,
    /// The vertical force, positive down into the soil: the crescent's alone.
    pub vertical: Newtons,
    /// Of the draft, the lateral failure's `Q`.
    pub lateral: Newtons,
}

/// Meyerhof's deep factors `(N'_c, N'_q)` for soil flowing round a narrow face at friction angle `friction`.
#[must_use]
pub fn lateral_factors(friction: Radians) -> (f64, f64) {
    let phi = friction.value().max(0.0);
    let eta = core::f64::consts::FRAC_PI_2;
    let theta = 0.75 * core::f64::consts::PI + eta - 0.5 * phi;
    let s = libm::sin(phi);
    let nq = (1.0 + s) * libm::exp(2.0 * theta * libm::tan(phi)) / (1.0 - s * libm::sin(2.0 * eta + phi));
    // Without friction, `(N'_q − 1) cot φ` is 0/0; its limit is `1 + 2θ` with `θ = 5π/4`.
    let nc = if phi < 1e-6 { 1.0 + 2.0 * theta } else { (nq - 1.0) * libm::cos(phi) / s };
    (nc, nq)
}

/// `Q` for `tine` failing laterally from `critical` down to its depth.
fn lateral(tine: &Tool, critical: f64) -> f64 {
    let (nc, nq) = lateral_factors(tine.friction);
    let (d, w) = (tine.depth.value(), tine.width.value());
    let k0 = 1.0 - libm::sin(tine.friction.value().max(0.0));
    let gamma = tine.unit_weight.value();
    w * tine.cohesion.value() * nc * (d - critical) + 0.5 * k0 * gamma * w * nq * (d * d - critical * critical)
}

/// The crescent's cut for `tine` to `critical`.
fn crescent(tine: &Tool, critical: f64) -> Option<crate::Cut> {
    cut(&Tool { depth: Meters::new(critical), crescents: true, ..*tine })
}

/// The forces on the shank `tine` (its face's rake, width and working depth, and the soil); `None` where the crescent's
/// cut is not defined at any depth.
#[must_use]
pub fn rip(tine: &Tool) -> Option<RipForce> {
    let d = tine.depth.value();
    if d.is_nan() || d <= 0.0 {
        return None;
    }
    let draft = |dc: f64| crescent(tine, dc).map(|c| c.draft.value() + lateral(tine, dc));
    let (mut critical, mut least_draft) = least(draft, SHALLOWEST * d, d)?;
    // The bracket's last point is the working depth itself; keep it exactly where it is the least.
    if let Some(whole) = draft(d)
        && whole <= least_draft
    {
        (critical, least_draft) = (d, whole);
    }
    let upper = crescent(tine, critical)?;
    Some(RipForce {
        critical: Meters::new(critical),
        draft: Newtons::new(least_draft),
        vertical: upper.vertical,
        lateral: Newtons::new(lateral(tine, critical)),
    })
}
