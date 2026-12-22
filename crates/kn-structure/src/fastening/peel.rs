//! Joints that give to peel and shear together (`damage-wear-structure.md` §4.2 item 3 and §4.3): a resistance spot
//! weld and an adhesive bond. Each breaks once `(peel / peel_u)² + (shear / shear_u)² ≥ 1`, an ellipse in the two
//! loads (Lin, Pan, Tyan, Prasad, *Int. J. Solids Struct.* 39(1), 2002, for spot welds; the same quadratic criterion
//! for structural adhesives). Peel is far weaker than shear in both (a spot weld's `F_n,u` about 0.25–0.40 of
//! `F_s,u`), which is why a flange unzips and a windscreen's bead lets go at its edge. Compression across the joint
//! takes no peel.

use kn_math::det;
use kn_units::{Kelvin, Newtons, Pascals, SquareMeters};

/// A spot weld's breaking forces.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SpotWeld {
    /// The shear that breaks it alone, `F_s,u`.
    pub shear_ultimate: Newtons,
    /// The peel (cross-tension) that breaks it alone, `F_n,u`.
    pub peel_ultimate: Newtons,
}

impl SpotWeld {
    /// Its utilisation under a `shear` force in the sheets' plane and a `peel` force across them: 1 or more breaks it.
    #[must_use]
    pub fn utilisation(&self, shear: Newtons, peel: Newtons) -> f64 {
        ellipse(shear.value().abs(), self.shear_ultimate.value(), peel.value().max(0.0), self.peel_ultimate.value())
    }
}

/// An adhesive bond's area and strengths.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bond {
    /// The bonded area.
    pub area: SquareMeters,
    /// The shear strength `τ_u`.
    pub shear_ultimate: Pascals,
    /// The peel strength `σ_p,u`.
    pub peel_ultimate: Pascals,
}

impl Bond {
    /// Its utilisation under a `shear` force along the bond and a `peel` force pulling it apart, spread over its area:
    /// 1 or more breaks it.
    #[must_use]
    pub fn utilisation(&self, shear: Newtons, peel: Newtons) -> f64 {
        let a = self.area.value();
        if a <= 0.0 {
            return f64::INFINITY;
        }
        ellipse(
            shear.value().abs() / a,
            self.shear_ultimate.value(),
            peel.value().max(0.0) / a,
            self.peel_ultimate.value(),
        )
    }

    /// The bond at temperature `t`, its adhesive's glass transition at `glass`: past it the glue is a rubber, and holds a
    /// tenth of what it did (estimates of a structural epoxy's: 90 % lost, over some 25 K about the transition).
    #[must_use]
    pub fn at(&self, t: Kelvin, glass: Kelvin) -> Self {
        let left = 1.0 - 0.9 / (1.0 + det::exp((glass.value() - t.value()) / 6.0));
        Self { shear_ultimate: left * self.shear_ultimate, peel_ultimate: left * self.peel_ultimate, ..*self }
    }
}

/// `√((s / s_u)² + (p / p_u)²)`: the quadratic criterion's utilisation, so that 1 is the break whatever the mix.
fn ellipse(s: f64, s_u: f64, p: f64, p_u: f64) -> f64 {
    let part = |x: f64, u: f64| {
        if u > 0.0 {
            x / u
        } else if x > 0.0 {
            f64::INFINITY
        } else {
            0.0
        }
    };
    kn_math::det::hypot(part(s, s_u), part(p, p_u))
}
