//! Bolts and fillet welds (`damage-wear-structure.md` §4; plan 1.25).
//!
//! **A bolt** is tightened to its assembly preload `F_M` by a torque split between the thread and the head
//! (VDI 2230-1:2015 §5.4.2, with the thread's lead and flank angle exact for small angles):
//! `M_A = F_M (P / 2π + d₂ μ_G / (2 cos 30°) + r_km μ_K)`. A joint it clamps slips once the shear passes the faying
//! surfaces' friction, `n μ F_M` (EN 1993-1-8 §3.9), and the bolt shears off through its threads at `α_v f_ub A_s`
//! (EN 1993-1-8 table 3.4, the material factor left out since this is the real break).
//!
//! **A fillet weld** carries its loads through its throat `a` over its length `L` (EN 1993-1-8 §4.5.3.2, the
//! directional method): a force across the weld, square to its plate, puts `σ⊥ = τ⊥ = F / (√2 a L)` on the throat
//! at 45°, a force along it `τ∥ = F / (a L)`, and the throat is judged by `σ_eq = √(σ⊥² + 3 (τ⊥² + τ∥²))` against
//! `f_u / β_w`, which here is the break.
//!
//! Beside them, in this folder: a bolt under tension as well as shear and the plate it bears on ([`Bearing`]), pin
//! lugs ([`Lug`]), pipe flanges ([`Flange`]), rivets ([`Rivet`]), nuts that work loose ([`Nut`]) and the blows that turn
//! them ([`ImpactDrive`]), aluminium softened beside
//! a weld ([`Tempered`]), and the joints that give to peel and shear together ([`SpotWeld`], [`Bond`]).
//!
//! **A seam** is a fillet laid all round a member's end, a box's or a tube's, where it is welded to the next part. It
//! carries the joint's load as a weld group of lines (Blodgett, *Design of Welded Structures*, 1966, §7.4): the axial
//! force and the bending moments put a force per length across the weld, `|N|/L + |M_y|/W_y + |M_z|/W_z` with the
//! group's line moduli (a box `b d + d²/3`, a ring `π d² / 4`), and the shear and the twist one along it, each shear
//! by the sides that lie along it and the twist by Bredt's `T / 2A`. Both are taken at the worst corner at once, on the
//! safe side.

mod axial;
mod flange;
mod heated;
mod impact;
mod loosen;
mod lug;
mod peel;
mod rivet;

pub use axial::{Across, Along, Bearing};
pub use flange::{Flange, Pulls};
pub use heated::Tempered;
pub use impact::{Blow, ImpactDrive};
pub use loosen::Nut;
pub use lug::{Lug, LugStrength};
pub use peel::{Bond, SpotWeld};
pub use rivet::Rivet;

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons, Pascals, SquareMeters};

/// A bolt and how it is tightened.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bolt {
    /// Thread pitch `P`.
    pub pitch: Meters,
    /// Pitch diameter `d₂`.
    pub pitch_diameter: Meters,
    /// Tensile stress area `A_s`.
    pub stress_area: SquareMeters,
    /// The head's (or nut's) mean friction radius `r_km`.
    pub head_radius: Meters,
    /// Thread friction `μ_G`.
    pub thread_friction: f64,
    /// Head friction `μ_K`.
    pub head_friction: f64,
    /// Ultimate strength `f_ub`.
    pub ultimate: Pascals,
    /// EN 1993-1-8's shear factor through the threads `α_v`: 0.6 for classes 4.6, 5.6 and 8.8, 0.5 for 10.9.
    pub shear_factor: f64,
}

/// What a bolted joint holds before it gives: friction until it slips, then the bolt's shank in shear.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clamp {
    /// The bolt.
    pub bolt: Bolt,
    /// Its preload `F_M`.
    pub preload: Newtons,
    /// The faying surfaces' friction coefficient.
    pub faying_friction: f64,
    /// How many faying surfaces it clamps.
    pub surfaces: u32,
}

impl Bolt {
    /// The tightening torque that gives `preload`.
    #[must_use]
    pub fn torque(&self, preload: Newtons) -> NewtonMeters {
        let thread = self.pitch.value() / (2.0 * core::f64::consts::PI)
            + self.pitch_diameter.value() * self.thread_friction / (2.0 * det::cos(core::f64::consts::PI / 6.0));
        NewtonMeters::new(preload.value() * (thread + self.head_radius.value() * self.head_friction))
    }

    /// The shear that cuts it through its threads.
    #[must_use]
    pub fn shear_off(&self) -> Newtons {
        Newtons::new(self.shear_factor * self.ultimate.value() * self.stress_area.value())
    }
}

impl Clamp {
    /// The shear at which its faying surfaces slip.
    #[must_use]
    pub fn slip(&self) -> Newtons {
        Newtons::new(f64::from(self.surfaces) * self.faying_friction * self.preload.value())
    }

    /// What it does under `shear`: holds by friction, has slipped onto the shank, or has sheared off.
    #[must_use]
    pub fn state(&self, shear: Newtons) -> Bolted {
        if shear <= self.slip() {
            Bolted::Held
        } else if shear < self.bolt.shear_off() {
            Bolted::Slipped
        } else {
            Bolted::Broken
        }
    }
}

/// A bolted joint's state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Bolted {
    /// Friction holds it.
    Held,
    /// It has slipped into bearing on the shank.
    Slipped,
    /// The bolt has sheared off.
    Broken,
}

/// A fillet weld.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fillet {
    /// Throat thickness `a`.
    pub throat: Meters,
    /// Length `L`.
    pub length: Meters,
    /// The parent metal's ultimate strength `f_u`.
    pub ultimate: Pascals,
    /// EN 1993-1-8 table 4.1's correlation factor `β_w` (0.9 for S355).
    pub correlation: f64,
}

/// The stresses on a fillet's throat.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Throat {
    /// Normal to the throat, `σ⊥`.
    pub normal: Pascals,
    /// Across the weld in the throat, `τ⊥`.
    pub across: Pascals,
    /// Along the weld, `τ∥`.
    pub along: Pascals,
    /// The equivalent stress `√(σ⊥² + 3 (τ⊥² + τ∥²))`.
    pub equivalent: Pascals,
    /// `σ_eq` over `f_u / β_w`: 1 or more breaks it.
    pub utilisation: f64,
}

impl Fillet {
    /// The throat's stresses under a force `across` the weld (square to its plate) and one `along` it.
    #[must_use]
    pub fn throat(&self, across: Newtons, along: Newtons) -> Throat {
        let area = self.throat.value() * self.length.value();
        if area <= 0.0 {
            return Throat::default();
        }
        let s = across.value() / (core::f64::consts::SQRT_2 * area);
        let t = along.value() / area;
        let equivalent = det::sqrt(s * s + 3.0 * (s * s + t * t));
        let limit = self.ultimate.value() / self.correlation;
        Throat {
            normal: Pascals::new(s),
            across: Pascals::new(s),
            along: Pascals::new(t),
            equivalent: Pascals::new(equivalent),
            utilisation: if limit > 0.0 { equivalent / limit } else { f64::INFINITY },
        }
    }

    /// The force across it that breaks it, with nothing along it.
    #[must_use]
    pub fn breaking_force(&self) -> Newtons {
        let unit = self.throat(Newtons::new(1.0), Newtons::new(0.0)).utilisation;
        Newtons::new(if unit > 0.0 { 1.0 / unit } else { f64::INFINITY })
    }
}

/// A seam's outline: a box's sizes along the joint frame's local y and z, or a tube's diameter.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Outline {
    /// A rectangle all round.
    Box {
        /// Size along local y.
        y: Meters,
        /// Size along local z.
        z: Meters,
    },
    /// A circle all round.
    Round {
        /// Its diameter.
        diameter: Meters,
    },
}

/// A fillet laid all round a member's end.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Seam {
    /// Throat thickness `a`.
    pub throat: Meters,
    /// The outline it follows.
    pub outline: Outline,
    /// The parent metal's ultimate strength `f_u`.
    pub ultimate: Pascals,
    /// EN 1993-1-8's correlation factor `β_w`.
    pub correlation: f64,
}

impl Seam {
    /// The throat's stresses at its worst place under the joint `load` (joint frame, x along the member).
    #[must_use]
    pub fn throat(&self, load: &crate::JointLoad) -> Throat {
        let a = self.throat.value();
        let (n, fy, fz) = (load.force.x.abs(), load.force.y.abs(), load.force.z.abs());
        let (t, my, mz) = (load.moment.x.abs(), load.moment.y.abs(), load.moment.z.abs());
        let (across, along) = match self.outline {
            Outline::Box { y, z } => {
                let (y, z) = (y.value(), z.value());
                let length = 2.0 * (y + z);
                // About y the depth is along z, about z along y.
                let (wy, wz) = (y * z + z * z / 3.0, z * y + y * y / 3.0);
                let share = |f: f64, side: f64| if side > 0.0 { f / (2.0 * side) } else { 0.0 };
                let twist = if y * z > 0.0 { t / (2.0 * y * z) } else { 0.0 };
                (n / length + my / wy + mz / wz, share(fy, y) + share(fz, z) + twist)
            }
            Outline::Round { diameter } => {
                let d = diameter.value();
                let pi = core::f64::consts::PI;
                let (length, w) = (pi * d, pi * d * d / 4.0);
                (n / length + det::hypot(my, mz) / w, 2.0 * det::hypot(fy, fz) / length + 2.0 * t / (pi * d * d))
            }
        };
        if a <= 0.0 {
            return Throat::default();
        }
        let (s, l) = (across / (core::f64::consts::SQRT_2 * a), along / a);
        let equivalent = det::sqrt(4.0 * s * s + 3.0 * l * l);
        let limit = self.ultimate.value() / self.correlation;
        Throat {
            normal: Pascals::new(s),
            across: Pascals::new(s),
            along: Pascals::new(l),
            equivalent: Pascals::new(equivalent),
            utilisation: if limit > 0.0 { equivalent / limit } else { f64::INFINITY },
        }
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod joints;
