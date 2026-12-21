//! A bolted joint under tension as well as shear, and the plate it bears on (`damage-wear-structure.md` §4.1 items 2
//! and 3).
//!
//! **Load sharing and gaping (VDI 2230-1:2015 §5.2).** With the joint's load factor `Φ_n = δ_P / (δ_S + δ_P)`, an
//! external tension `F_A` on a bolt leaves the plates clamped by `F_K = F_M − (1 − Φ_n) F_A` and the bolt carrying
//! `F_S = F_M + Φ_n F_A`. Once `F_K` reaches nothing the joint gapes and the bolt carries `F_A` whole, until it breaks
//! in tension at `A_s f_ub`. The faying surfaces' friction then holds only what is left clamped, `n μ F_K`.
//!
//! **Tension with shear (EN 1993-1-8 table 3.4).** A bolt in shear and tension breaks once
//! `F_v / F_v,u + F_t / (1.4 F_t,u) ≥ 1` or `F_t ≥ F_t,u`, with the real breaking strengths (no material factors).
//!
//! **Bearing (EN 1993-1-8 table 3.4).** The plate a bolt bears on gives at `k₁ α_b f_u d t`, with `α_b` the least of
//! `α_d`, `f_ub / f_u` and 1 (`α_d = e₁ / 3d₀` at an end, `p₁ / 3d₀ − ¼` inside) and `k₁` the lesser of 2.5 and
//! `2.8 e₂ / d₀ − 1.7` at an edge (`1.4 p₂ / d₀ − 1.7` inside).

use kn_units::{Meters, Newtons, Pascals};

use super::Clamp;

impl Clamp {
    /// The force still clamping the plates under an external tension `axial` on the bolt, with the joint's load
    /// factor `load_factor` (`Φ_n`); none or less means the joint gapes.
    #[must_use]
    pub fn clamping(&self, axial: Newtons, load_factor: f64) -> Newtons {
        Newtons::new(self.preload.value() - (1.0 - load_factor) * axial.value().max(0.0))
    }

    /// The force in the bolt under an external tension `axial`: the preload and its share while the joint holds,
    /// the whole tension once it gapes.
    #[must_use]
    pub fn bolt_force(&self, axial: Newtons, load_factor: f64) -> Newtons {
        let a = axial.value().max(0.0);
        if self.clamping(axial, load_factor).value() > 0.0 {
            Newtons::new(self.preload.value() + load_factor * a)
        } else {
            Newtons::new(a)
        }
    }

    /// The external tension at which the joint gapes, `F_M / (1 − Φ_n)`.
    #[must_use]
    pub fn gaping(&self, load_factor: f64) -> Newtons {
        let rest = 1.0 - load_factor;
        Newtons::new(if rest > 0.0 { self.preload.value() / rest } else { f64::INFINITY })
    }

    /// The shear its faying surfaces hold under an external tension, `n μ F_K` (none once it gapes).
    #[must_use]
    pub fn slip_under(&self, axial: Newtons, load_factor: f64) -> Newtons {
        let left = self.clamping(axial, load_factor).value().max(0.0);
        Newtons::new(f64::from(self.surfaces) * self.faying_friction * left)
    }

    /// The tension that breaks the bolt, `A_s f_ub`.
    #[must_use]
    pub fn tensile_break(&self) -> Newtons {
        Newtons::new(self.bolt.stress_area.value() * self.bolt.ultimate.value())
    }

    /// The bolt's utilisation under `shear` (on its threads) and the tension it carries, `tension`: the greater of
    /// `F_v / F_v,u + F_t / (1.4 F_t,u)` and `F_t / F_t,u`. 1 or more breaks it.
    #[must_use]
    pub fn interaction(&self, shear: Newtons, tension: Newtons) -> f64 {
        let (vu, tu) = (self.bolt.shear_off().value(), self.tensile_break().value());
        if vu <= 0.0 || tu <= 0.0 {
            return f64::INFINITY;
        }
        let t = tension.value().max(0.0) / tu;
        (shear.value().abs() / vu + t / 1.4).max(t)
    }
}

/// Where a bolt stands along the load: at the plate's end, `e₁` from its hole's centre, or inside a row, `p₁` from the
/// next bolt.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Along {
    /// An end bolt, `e₁`.
    End(Meters),
    /// An inner bolt, `p₁`.
    Inner(Meters),
}

/// Where a bolt stands across the load: at the plate's edge, `e₂`, or inside, `p₂` from the next line of bolts.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Across {
    /// An edge bolt, `e₂`.
    Edge(Meters),
    /// An inner bolt, `p₂`.
    Inner(Meters),
}

/// A plate a bolt bears on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bearing {
    /// The bolt's diameter `d`.
    pub diameter: Meters,
    /// The hole's diameter `d₀`.
    pub hole: Meters,
    /// The plate's thickness `t`.
    pub thickness: Meters,
    /// The plate's ultimate strength `f_u`.
    pub plate_ultimate: Pascals,
    /// The bolt's ultimate strength `f_ub`.
    pub bolt_ultimate: Pascals,
    /// Where it stands along the load.
    pub along: Along,
    /// Where it stands across it.
    pub across: Across,
}

impl Bearing {
    /// The force on the bolt that tears or crushes the plate, `k₁ α_b f_u d t`.
    #[must_use]
    pub fn breaking_force(&self) -> Newtons {
        let d0 = self.hole.value();
        if d0 <= 0.0 || self.plate_ultimate.value() <= 0.0 {
            return Newtons::new(0.0);
        }
        let alpha_d = match self.along {
            Along::End(e1) => e1.value() / (3.0 * d0),
            Along::Inner(p1) => p1.value() / (3.0 * d0) - 0.25,
        };
        let alpha_b = alpha_d.min(self.bolt_ultimate.value() / self.plate_ultimate.value()).clamp(0.0, 1.0);
        let k1 = match self.across {
            Across::Edge(e2) => 2.8 * e2.value() / d0 - 1.7,
            Across::Inner(p2) => 1.4 * p2.value() / d0 - 1.7,
        }
        .clamp(0.0, 2.5);
        Newtons::new(k1 * alpha_b * self.plate_ultimate.value() * self.diameter.value() * self.thickness.value())
    }
}
