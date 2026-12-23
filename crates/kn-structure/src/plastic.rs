//! A member's section past its yield: the plastic hinge a tough one turns on before it breaks
//! (`docs/design/damage-wear-structure.md` §3.1; plan 1.25).
//!
//! Past first yield the yielded fibres carry `f_y` and no more while those nearer the middle take up load, until the
//! whole section yields at its plastic moment `M_p = W_pl f_y` (Neal, *The Plastic Methods of Structural Analysis*, 3rd
//! ed., 1977, ch. 1): 1.5 times the moment of first yield for a rectangle, 1.7 for a round bar. There it turns as a
//! hinge, over a length of about half its depth, and hardens until its outer fibre reaches the strain it ruptures at:
//!
//! - **Plastic moduli** (Gere and Goodno, *Mechanics of Materials*, 8th ed., section 6.10): `b h² / 4`, `d³ / 6`, and
//!   `(D³ − d³) / 6` for a tube.
//! - **With an axial force** of `n` of the section's own yield force, `1 − n²` of it is left for a rectangle and a
//!   solid round, `cos(π n / 2)` for a thin tube (Neal 1977, ch. 6).
//! - **Across both axes** a rectangle yields on `(m_y / M_y)^1.66 + (m_z / M_z)^1.66 = 1` (EN 1993-1-1, section 6.2.9.1
//!   (6), a rectangular section's exponent); a round one on a circle.
//! - **The turn at rupture**: a hinge length `L_p = d / 2` at the curvature `2 ε / d` that strains the outer fibre by `ε`
//!   turns by `ε` radians, whatever the depth. Up to it the moment climbs in a line from `W_pl f_y` to `W_pl f_u`.

mod tipping;

use kn_math::{DVec3, det};
use kn_units::{NewtonMeters, NewtonMetersPerRadian, Pascals, Radians};

use crate::member::{folded, steel};
use crate::{JointLoad, Member, Section, Stress};

pub use tipping::{Bends, Unheld};

/// EN 1993-1-1's exponent for a rectangular section bent about both axes.
const BIAXIAL: f64 = 1.66;

/// How far a material stretches before it ruptures.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ductility {
    /// The strain its outer fibre ruptures at.
    pub rupture: f64,
}

impl Ductility {
    /// Structural steel S355: 20 % (EN 10025-2's least elongation over 5.65 √S₀, 3 to 40 mm thick, is 22 % along the
    /// rolling and 20 % across it).
    pub const S355: Self = Self { rupture: 0.20 };
    /// High-strength steel S960QL: 10 % (EN 10025-6's least elongation).
    pub const S960: Self = Self { rupture: 0.10 };
    /// Aluminium 6061-T6: 10 % (ASTM B221's least elongation from 6.3 mm up).
    pub const AL_6061_T6: Self = Self { rupture: 0.10 };
}

impl Section {
    /// The plastic section moduli about local `y` and `z`, m³.
    #[must_use]
    pub fn plastic_moduli(&self) -> [f64; 2] {
        match *self {
            Self::Rectangle { y, z } => {
                let (b, h) = (y.value(), z.value());
                [b * h * h / 4.0, h * b * b / 4.0]
            }
            Self::Round { diameter } => [diameter.value().powi(3) / 6.0; 2],
            Self::Tube { outer_diameter, wall } => {
                let (d, bore) = (outer_diameter.value(), (outer_diameter - wall * 2.0).value().max(0.0));
                [(d * d * d - bore * bore * bore) / 6.0; 2]
            }
            Self::I { .. } | Self::Box { .. } => self.profile().map_or([0.0; 2], |p| {
                let p = p.properties();
                [p.minor.plastic.value(), p.major.plastic.value()]
            }),
            // About its own weak axis and its strong one, where it is an angle.
            Self::Channel { .. } | Self::Angle { .. } | Self::Hat { .. } => {
                self.open().map_or([0.0; 2], |o| [o.weak[2], o.strong[2]])
            }
        }
    }

    /// The moment the whole section yields at, bent about `axis` (its `y` and `z` parts) under the axial force `axial`,
    /// N, its fibres carrying `strength`.
    #[must_use]
    pub fn plastic_moment(&self, axis: DVec3, axial: f64, strength: Pascals) -> NewtonMeters {
        let f = strength.value();
        let n = (axial.abs() / (self.area().value() * f)).min(1.0);
        if let Some(p) = self.profile() {
            let across = DVec3::new(0.0, axis.y, axis.z).normalize_or(DVec3::Y);
            return NewtonMeters::new(steel::plastic_moment(&p, across, n, strength));
        }
        if let Some(o) = self.open() {
            let across = DVec3::new(0.0, axis.y, axis.z).normalize_or(DVec3::Y);
            return NewtonMeters::new(self.ripples(strength) * folded::plastic_moment(&o, across, n, strength));
        }
        let left = match self {
            Self::Rectangle { .. } | Self::Round { .. } => 1.0 - n * n,
            Self::Tube { .. } => det::cos(core::f64::consts::FRAC_PI_2 * n),
            _ => 1.0,
        };
        let [wy, wz] = self.plastic_moduli();
        let across = DVec3::new(0.0, axis.y, axis.z).normalize_or(DVec3::Y);
        let modulus = match self {
            Self::Rectangle { .. } if wy > 0.0 && wz > 0.0 => {
                let part = |u: f64, w: f64| det::pow(u.abs() / w, BIAXIAL);
                det::pow(part(across.y, wy) + part(across.z, wz), -1.0 / BIAXIAL)
            }
            _ => wy,
        };
        NewtonMeters::new(left.max(0.0) * modulus * f)
    }
}

/// A member's plastic hinge: how far it has turned for good about each axis, and what the turning did to it. Hardening is
/// kinematic (Simo and Hughes, *Computational Inelasticity*, 1998, section 1.4): turned one way it is stronger that way and
/// weaker back by the same.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bent {
    /// What it can stretch.
    pub ductility: Ductility,
    /// The turn it keeps, a rotation vector in the member's own axes, rad (`y` and `z` parts).
    pub turn: DVec3,
    /// The work its bending took, J.
    pub work: f64,
    /// How far it runs with nothing to hold it sideways; `None` for one held all along.
    #[serde(default)]
    pub unheld: Option<Unheld>,
    /// How far it has rolled over about its own length, rad, once it has tipped.
    #[serde(default)]
    pub roll: f64,
}

impl Bent {
    /// A straight member that ruptures as `ductility` says.
    #[must_use]
    pub const fn straight(ductility: Ductility) -> Self {
        Self { ductility, turn: DVec3::ZERO, work: 0.0, unheld: None, roll: 0.0 }
    }

    /// The hardening about `axis`, N·m/rad: from `W_pl f_y` to `W_pl f_u` over the turn at rupture.
    #[must_use]
    pub fn hardening(&self, member: &Member, axis: DVec3) -> NewtonMetersPerRadian {
        let axis = self.rolled(axis);
        let at = |f: Pascals| member.section.plastic_moment(axis, 0.0, f).value();
        let climb = at(member.material.ultimate_strength) - at(member.material.yield_strength);
        NewtonMetersPerRadian::new(climb.max(0.0) / self.rupture().value())
    }

    /// The turn it ruptures at.
    #[must_use]
    pub fn rupture(&self) -> Radians {
        Radians::new(self.ductility.rupture.max(1e-6))
    }

    /// The axis `load` turns a member on about, the way it turns: a joint's load is what holds its child, so the child
    /// turns against the moment it is given. `None` with no bending.
    #[must_use]
    pub fn turns_about(load: &JointLoad) -> Option<DVec3> {
        DVec3::new(0.0, -load.moment.y, -load.moment.z).try_normalize()
    }

    /// The moment that turns it on about `axis` (a unit vector in its own axes, the way it turns), under the axial force
    /// `axial`.
    #[must_use]
    pub fn yields_at(&self, member: &Member, axis: DVec3, axial: f64) -> NewtonMeters {
        let fresh = self.fresh(member, self.rolled(axis), axial);
        let back = self.hardening(member, axis).value() * self.turn.dot(axis);
        // Turned back after a long bend it still takes a little: its fibres' own yield never falls to nothing.
        NewtonMeters::new(det::max(fresh + back, 0.1 * fresh))
    }

    /// The axis `load` turns the member on about, if it passes what it takes.
    #[must_use]
    pub fn yielding(&self, member: &Member, load: &JointLoad) -> Option<DVec3> {
        self.bends(member, load).and_then(|b| (b.past > 1.0).then_some(b.axis))
    }

    /// The stresses `load` causes in it: the elastic ones ([`Section::stress`]), its bending no more than its outer fibre
    /// has hardened to, from its yield strength fresh to its ultimate at rupture.
    #[must_use]
    pub fn stress(&self, member: &Member, load: &JointLoad) -> Stress {
        let load = &JointLoad { force: self.rolled(load.force), moment: self.rolled(load.moment) };
        let elastic = member.section.stress(load, &member.material);
        let (fresh, last) = (member.material.yield_strength.value(), member.material.ultimate_strength.value());
        let share = (self.turn.length() / self.rupture().value()).min(1.0);
        let most = fresh + (last - fresh) * share;
        let bending = elastic.bending.value();
        if bending <= most {
            return elastic;
        }
        let part = most / bending;
        let held = JointLoad { moment: DVec3::new(load.moment.x, load.moment.y * part, load.moment.z * part), ..*load };
        member.section.stress(&held, &member.material)
    }

    /// Whether it has turned as far as it can.
    #[must_use]
    pub fn ruptured(&self) -> bool {
        self.turn.length() >= self.rupture().value()
    }
}

#[cfg(test)]
mod tests;
