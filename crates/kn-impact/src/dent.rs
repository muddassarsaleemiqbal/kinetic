//! A panel denting, tearing and holed (`damage-wear-impacts.md` §4.2). The plastic work a contact puts into a panel
//! of thickness `t` and yield `f_y` goes into yield-line bending, `M_p = f_y t² / 4`, and membrane stretch, `N_p = f_y
//! t` (Jones, *Structural Impact*, 2nd ed. 2012, ch. 6 and 7; Wierzbicki and Bhat, 1986):
//!
//! ```text
//! U(w) = π M_p w (2 + c) + (π/3) N_p w²
//! ```
//!
//! so each new joule deepens the dent by the root of one quadratic. A ductile panel tears where its membrane strain,
//! about `½ (w / R)²` over the dent's reach `R`, passes its fracture strain; a brittle one (a composite) takes no
//! permanent dent and splinters instead once its strain passes its own; a thermoplastic one springs back from shallow
//! dents. A sharp punch of diameter `d` shears a plug out once its force passes `π d t f_u / √3` (Jones §7.5), the hole
//! the plug's own area.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Joules, Meters, Newtons, Pascals, SquareMeters};

/// How a panel's material gives way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Character {
    /// Steel or aluminium: dents and creases, tears past its fracture strain.
    Ductile,
    /// A thermoplastic fascia: springs back from dents shallower than its elastic strain allows.
    Thermoplastic {
        /// The membrane strain it springs back from.
        spring_back: f64,
    },
    /// A composite: no permanent dent, splinters past its fracture strain.
    Brittle,
}

/// A panel where it was struck.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Panel {
    /// Thickness `t`.
    pub thickness: Meters,
    /// Yield (or for a brittle panel, failure) strength `f_y`.
    pub yield_strength: Pascals,
    /// Ultimate strength `f_u`.
    pub ultimate: Pascals,
    /// Fracture strain `ε_f`.
    pub ductility: f64,
    /// The crease factor `c` of the yield lines.
    pub crease: f64,
    /// The dent's reach `R`, out to the nearest stiffener or edge.
    pub reach: Meters,
    /// How it gives way.
    pub character: Character,
}

/// What a blow left.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dent {
    /// The permanent depth.
    pub depth: Meters,
    /// It tore through.
    pub torn: bool,
    /// It splintered (a brittle panel).
    pub splintered: bool,
}

/// A sharp punch: a tow bar, a rock's point, a fork tine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Punch {
    /// Its diameter.
    pub diameter: Meters,
}

impl Panel {
    /// The plastic work in a dent of depth `depth`.
    #[must_use]
    pub fn energy(&self, depth: Meters) -> Joules {
        let (t, fy, w) = (self.thickness.value(), self.yield_strength.value(), depth.value().max(0.0));
        let (mp, np) = (fy * t * t / 4.0, fy * t);
        Joules::new(PI * mp * w * (2.0 + self.crease) + PI / 3.0 * np * w * w)
    }

    /// The depth a dent of `depth` reaches when `work` more is put into it: the root of `U(w') = U(w) + ΔE`.
    #[must_use]
    pub fn deepen(&self, depth: Meters, work: Joules) -> Meters {
        let (t, fy) = (self.thickness.value(), self.yield_strength.value());
        let (a, b) = (PI / 3.0 * fy * t, PI * fy * t * t / 4.0 * (2.0 + self.crease));
        let target = self.energy(depth).value() + work.value().max(0.0);
        if a <= 0.0 {
            return depth;
        }
        Meters::new((-b + det::sqrt(b * b + 4.0 * a * target)) / (2.0 * a))
    }

    /// The membrane strain of a dent of depth `depth`.
    #[must_use]
    pub fn strain(&self, depth: Meters) -> f64 {
        let r = self.reach.value();
        if r <= 0.0 { f64::INFINITY } else { 0.5 * (depth.value() / r) * (depth.value() / r) }
    }

    /// What `work` of plastic work does to the panel, already dented `depth`.
    #[must_use]
    pub fn strike(&self, depth: Meters, work: Joules) -> Dent {
        let reached = self.deepen(depth, work);
        let strain = self.strain(reached);
        match self.character {
            Character::Ductile => Dent { depth: reached, torn: strain > self.ductility, splintered: false },
            Character::Thermoplastic { spring_back } => {
                let kept = if strain <= spring_back { depth } else { reached };
                Dent { depth: kept, torn: strain > self.ductility, splintered: false }
            }
            Character::Brittle => Dent { depth, torn: false, splintered: strain > self.ductility },
        }
    }

    /// The force at which `punch` shears a plug out, `π d t f_u / √3`.
    #[must_use]
    pub fn tearing_force(&self, punch: Punch) -> Newtons {
        let (d, t, fu) = (punch.diameter.value(), self.thickness.value(), self.ultimate.value());
        Newtons::new(PI * d * t * fu / det::sqrt(3.0))
    }

    /// The hole `punch` opens at `force`: none below the tearing force, the plug's own area past it.
    #[must_use]
    pub fn hole(&self, punch: Punch, force: Newtons) -> SquareMeters {
        let d = punch.diameter.value();
        SquareMeters::new(if force > self.tearing_force(punch) { PI * d * d / 4.0 } else { 0.0 })
    }
}

#[cfg(test)]
mod tests;
