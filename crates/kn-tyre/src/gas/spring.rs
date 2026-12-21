//! The vertical spring (`tyres.md` §3.1): Rhyne's stiffness of a belted radial (Rhyne, "Development of a vertical
//! stiffness relationship for belted radial tires", *Tire Sci. Technol.* 33(3):136–155, 2005), with the carcass's own
//! share, and the rim bottoming on folded sidewalls:
//!
//! ```text
//! K_z(p) = a_R · p_gauge · √(W · 2 r₀) + K_c          a_R = 2.346 radial, 2.10 bias-ply
//! K_c    = f_c / (1 − f_c) · a_R p₀ √(W · 2 r₀)        f_c = 0.12 radial, 0.22 bias-ply, 0.38 run-flat
//! F_z    = K_z δ + K_rim max(0, δ − δ_rim)              δ_rim = 0.80 h_sidewall (0.65 run-flat)
//! ```
//!
//! `K_c` is the share `f_c` of the stiffness at the placard pressure `p₀`, so it stays when the air is gone.

use kn_units::{Meters, Newtons, Pascals};

/// A tyre's vertical spring.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VerticalSpring {
    /// Rhyne's `a_R · √(W · 2 r₀)`, in metres: the stiffness per pascal of gauge pressure.
    pub per_pascal: f64,
    /// The carcass's own stiffness `K_c`, N/m.
    pub carcass: f64,
    /// The deflection where the rim meets the folded sidewalls, `δ_rim`.
    pub rim_travel: Meters,
    /// The rim's stiffness on the sidewalls, N/m.
    pub rim: f64,
}

impl VerticalSpring {
    /// The spring of a tyre `width` wide and `2 free` across, Rhyne's `a_R` `rhyne`, the carcass's share `share` of
    /// the stiffness at `placard`, bottoming at `rim_travel` on a rim of stiffness `rim` (N/m).
    #[must_use]
    pub fn rhyne(
        (width, free): (Meters, Meters),
        rhyne: f64,
        (share, placard): (f64, Pascals),
        (rim_travel, rim): (Meters, f64),
    ) -> Self {
        let per = rhyne * libm::sqrt((width.value() * 2.0 * free.value()).max(0.0));
        let f = share.clamp(0.0, 0.95);
        Self { per_pascal: per, carcass: f / (1.0 - f) * per * placard.value().max(0.0), rim_travel, rim }
    }

    /// The stiffness `K_z` at gauge pressure `gauge`, N/m.
    #[must_use]
    pub fn stiffness(&self, gauge: Pascals) -> f64 {
        self.per_pascal * gauge.value().max(0.0) + self.carcass
    }

    /// The load at deflection `deflection` and gauge pressure `gauge`, the rim's share past its travel.
    #[must_use]
    pub fn force(&self, deflection: Meters, gauge: Pascals) -> Newtons {
        let d = deflection.value().max(0.0);
        let bottom = (d - self.rim_travel.value()).max(0.0);
        Newtons::new(self.stiffness(gauge) * d + self.rim * bottom)
    }

    /// The deflection that carries `load` at gauge pressure `gauge`: the inverse of [`Self::force`].
    #[must_use]
    pub fn deflection(&self, load: Newtons, gauge: Pascals) -> Meters {
        let (f, k) = (load.value().max(0.0), self.stiffness(gauge));
        if k.is_nan() || k <= 0.0 {
            return Meters::new(0.0);
        }
        let travel = self.rim_travel.value();
        let d = f / k;
        if d <= travel {
            return Meters::new(d);
        }
        Meters::new(travel + (f - k * travel) / (k + self.rim))
    }

    /// Whether the rim is on the sidewalls at deflection `deflection`.
    #[must_use]
    pub fn bottomed(&self, deflection: Meters) -> bool {
        deflection.value() > self.rim_travel.value()
    }
}
