//! Members of I-beam and of box section: their stresses, how stiffly they twist, and what they yield at
//! (`damage-wear-structure.md` §2.2, §3.1).
//!
//! - **An I twists by warping.** Where its ends are welded to something stiff its flanges cannot slide lengthwise past one another,
//!   so each bends sideways: `σ_w = T ω_max √(E / (G I_t I_w))` at the flange tips by the weld, the most a length long beside
//!   `1 / κ` comes to ([`crate::Twisted`]), a stub's less. There the flanges carry the whole torque by shear, `1.5 T / (a b t_f)`; far
//!   from the weld St Venant's shear carries it, `T t_f / I_t`.
//! - **Held at both ends** a length `L` so turns by `T / (G I_t) (L − 2 tanh(κL/2) / κ)` (Trahair, *Flexural-Torsional Buckling of
//!   Structures*, 1993, ch. 10): four times as stiff as St Venant's at `κL = 4`.
//! - **A box** carries torque round its wall, `T / (2 A_m t)` (Bredt; Gere and Goodno, §3.11), and does not warp.
//! - **Yield** (EN 1993-1-1 §6.2.9.1): under an axial share `n` an I keeps `(1 − n) / (1 − a/2)` of its plastic moment about its strong
//!   axis and `1 − ((n − a) / (1 − a))²` about its weak one, `a` its web's share of its area, at most a half; a box keeps the first of
//!   them about both. Across both axes `(m_y)^α + (m_z)^β = 1`, 2 and `5 n` (at least 1) for an I, `1.66 / (1 − 1.13 n²)` (at
//!   most 6) for a box. Walls that ripple before they yield ([`effective_width`]) lose what they lose of it.

use kn_math::{DVec3, det};
use kn_units::{Meters, NewtonMeters, Pascals};

use super::{JointLoad, Section, Stress};
use crate::buckling::{Held, effective_width};
use crate::profile::{Profile, Properties};
use kn_body::Material;

/// Young's modulus over the shear modulus.
pub(crate) fn over_shear(material: &Material) -> f64 {
    2.0 * (1.0 + material.poissons_ratio)
}

impl Section {
    /// An I-beam's or a box's profile, its major axis the joint frame's `z`; `None` for a solid bar, a round tube and an open section folded from plates ([`super::folded`]).
    #[must_use]
    pub const fn profile(&self) -> Option<Profile> {
        match *self {
            Self::I { depth, width, web, flange } => {
                Some(Profile::I { depth, width, web, flange, root: Meters::new(0.0) })
            }
            Self::Box { height, width, wall } => Some(Profile::Box { height, width, wall, corner: Meters::new(0.0) }),
            Self::Rectangle { .. }
            | Self::Round { .. }
            | Self::Tube { .. }
            | Self::Channel { .. }
            | Self::Angle { .. }
            | Self::Hat { .. } => None,
        }
    }

    /// The torque that turns a `length` of it by a radian, its two ends held against warping, N·m.
    #[must_use]
    pub fn twisting_stiffness(&self, length: Meters, material: &Material) -> NewtonMeters {
        let l = length.value();
        let shear = material.youngs_modulus.value() / over_shear(material);
        let gj = shear * self.torsion_constant().value();
        let warping = match self.profile() {
            Some(p) => p.properties().warping.value(),
            None => self.open().map_or(0.0, |o| o.warping),
        };
        let free = if warping > 0.0 && gj > 0.0 {
            let kappa = det::sqrt(gj / (material.youngs_modulus.value() * warping));
            let half = 0.5 * kappa * l;
            // `1 − tanh x / x` is `x² / 3` where it would round away.
            l * if half < 1e-3 { half * half / 3.0 } else { 1.0 - det::tanh(half) / half }
        } else {
            l
        };
        NewtonMeters::new(gj / free)
    }
}

/// The stresses of `load` in a member of `profile`, whose properties are `p`.
pub(super) fn stress(profile: &Profile, p: &Properties, load: &JointLoad, material: &Material) -> Stress {
    let (t, axial) = (load.moment.x.abs(), load.axial().value() / p.area.value());
    let over = |m: f64, w: f64| if w > 0.0 { m.abs() / w } else { 0.0 };
    let bending = over(load.moment.y, p.minor.elastic.value()) + over(load.moment.z, p.major.elastic.value());
    // What the depth's walls and the width's carry the shear on; the torque's shear, free and by a held end; and the warping.
    let ([deep, wide], torsion, flanges, warped) = match *profile {
        Profile::I { depth, width, web, flange, .. } => {
            let (b, tw, tf) = (width.value(), web.value(), flange.value());
            let arm = depth.value() - tf;
            let (j, iw) = (p.torsion.value(), p.warping.value());
            let sectorial = 0.25 * arm * b;
            let held = t * sectorial * det::sqrt(over_shear(material) / (j * iw));
            ([arm * tw, 2.0 * b * tf / 1.5], t * tf.max(tw) / j, 1.5 * t / (arm * b * tf), held)
        }
        Profile::Box { height, width, wall, .. } => {
            let (h, b, w) = (height.value() - wall.value(), width.value() - wall.value(), wall.value());
            let round = t / (2.0 * h * b * w);
            ([2.0 * h * w / 1.2, 2.0 * b * w / 1.2], round, round, 0.0)
        }
        Profile::Tube { diameter, .. } => {
            let half = 0.5 * p.area.value();
            let round = t * 0.5 * diameter.value() / p.torsion.value();
            ([half; 2], round, round, 0.0)
        }
    };
    let shear = det::hypot(load.force.y / deep, load.force.z / wide);
    let normal = axial.abs() + bending;
    let mises = |sigma: f64, tau: f64| det::sqrt(sigma * sigma + 3.0 * tau * tau);
    let von_mises =
        mises(normal + warped, flanges).max(mises(normal, torsion)).max(mises(axial.abs(), shear + torsion));
    let brittle = super::rankine(material, (axial, bending + warped), (torsion.max(flanges), shear + torsion));
    Stress {
        axial: Pascals::new(axial),
        bending: Pascals::new(bending),
        torsion: Pascals::new(torsion.max(flanges)),
        shear: Pascals::new(shear),
        von_mises: Pascals::new(von_mises),
        utilisation: brittle.unwrap_or(von_mises / material.ultimate_strength.value()),
        yielded: brittle.is_none() && von_mises > material.yield_strength.value(),
    }
}

/// The moment a member of `profile` yields at whole, bent about `axis` (a unit vector, its `y` and `z` parts) under the share `n` of its
/// axial strength, its fibres carrying `strength`, N·m.
pub(crate) fn plastic_moment(profile: &Profile, axis: DVec3, n: f64, strength: Pascals) -> f64 {
    let p = profile.properties();
    let share = |c: f64, t: f64, held| effective_width(Meters::new(c), Meters::new(t), held, strength);
    let f = strength.value();
    let (strong, weak) = (p.major.plastic.value() * f, p.minor.plastic.value() * f);
    let left = |a: f64| ((1.0 - n) / (1.0 - 0.5 * a.min(0.5))).clamp(0.0, 1.0);
    let (major, minor, alpha, beta) = match *profile {
        Profile::I { width, web, flange, .. } => {
            let (b, tf) = (width.value(), flange.value());
            let a = (1.0 - 2.0 * b * tf / p.area.value()).clamp(0.0, 0.5);
            let past = ((n - a) / (1.0 - a)).max(0.0);
            let whole = share(0.5 * (b - web.value()), tf, Held::OneEdge);
            (strong * left(a) * whole, weak * (1.0 - past * past) * whole, 2.0, (5.0 * n).max(1.0))
        }
        Profile::Box { height, width, wall, .. } => {
            let (h, b, t) = (height.value(), width.value(), wall.value());
            let web = |side: f64| 1.0 - 2.0 * side * t / p.area.value();
            let power = (1.66 / (1.0 - 1.13 * n * n).max(0.01)).min(6.0);
            let wall = |side: f64| share(side - 2.0 * t, t, Held::BothEdges);
            (strong * left(web(b)) * wall(b), weak * left(web(h)) * wall(h), power, power)
        }
        Profile::Tube { .. } => {
            let kept = det::cos(core::f64::consts::FRAC_PI_2 * n);
            (strong * kept, strong * kept, 2.0, 2.0)
        }
    };
    if major <= 0.0 || minor <= 0.0 {
        return 0.0;
    }
    // How far along the axis the two shares come to one: the sum rises with it, so halving finds it.
    let (u, v) = (axis.z.abs() / major, axis.y.abs() / minor);
    let (mut low, mut high) = (0.0, major.max(minor) * 2.0);
    for _ in 0..48 {
        let m = 0.5 * (low + high);
        if det::pow(m * u, alpha) + det::pow(m * v, beta) < 1.0 { low = m } else { high = m }
    }
    0.5 * (low + high)
}

#[cfg(test)]
mod tests;
