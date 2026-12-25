//! Members of open section folded or rolled from plates, a channel, an angle or a hat: their stresses and what they yield at (`damage-wear-structure.md` §2.2, §3.1).
//!
//! - **Bent about their own axes.** A channel's and a hat's lie along the frame's; an angle's are turned, and a moment about the frame's is a part about each. The two parts' largest stresses are added,
//!   which is on the safe side.
//! - **A push that misses the shear centre twists** ([`crate::thin`]): the joint's force acts through the centroid.
//! - **Held by its end it twists by warping,** as an I does (`steel.rs`): `σ_w = T ω_max √(E / (G I_t I_w))` and `τ_w = T S_ω / (I_w t)`; far from the end St Venant's shear carries
//!   the torque, `T t / I_t`. An angle does not warp.
//! - **Yield:** the shares of its axial strength and of both plastic moments add to one (EN 1993-1-1 §6.2.1 (7)), and plates that ripple before they yield lose what they lose of it.

use kn_body::Material;
use kn_math::{DVec3, det};
use kn_units::{Meters, Pascals};

use super::steel::over_shear;
use super::{JointLoad, Section, Stress};
use crate::buckling::{Held, effective_width};
use crate::thin::{Open, open};

impl Section {
    /// The worth of a channel, an angle or a hat; none for any other.
    pub(crate) fn open(&self) -> Option<Open> {
        let half = |m: Meters| 0.5 * m.value();
        match *self {
            Self::Channel { depth, width, web, flange } => {
                let (h, b) = (half(depth - flange), width.value() - half(web));
                Some(open(&[[h, b], [h, 0.0], [-h, 0.0], [-h, b]], &[flange, web, flange].map(Meters::value)))
            }
            Self::Angle { high, wide, wall } => {
                let [a, b] = [high, wide].map(|leg| leg.value() - half(wall));
                Some(open(&[[a, 0.0], [0.0, 0.0], [0.0, b]], &[wall.value(); 2]))
            }
            Self::Hat { depth, crown, lip, wall } => {
                let (h, c) = (half(depth - wall), half(crown - wall));
                let l = c + half(wall) + lip.value();
                Some(open(&[[-h, -l], [-h, -c], [h, -c], [h, c], [-h, c], [-h, l]], &[wall.value(); 5]))
            }
            _ => None,
        }
    }

    /// Where a push across it must pass so as not to twist it, from its centroid along local `y` and `z`: a channel's behind its web, an angle's at its corner, any other's at its centroid or, a hat's, in its
    /// plane of symmetry.
    #[must_use]
    pub fn shear_centre(&self) -> [Meters; 2] {
        self.open().map_or([Meters::new(0.0); 2], |o| o.centre.map(Meters::new))
    }

    /// The share of its strength its thinnest plate keeps before it ripples, its fibres carrying `strength`: a channel's flange, an angle's longer leg, a hat's crown or lip.
    pub(crate) fn ripples(&self, strength: Pascals) -> f64 {
        let share = |c: Meters, t: Meters, held| effective_width(c, t, held, strength);
        match *self {
            Self::Channel { width, web, flange, .. } => share(width - web, flange, Held::OneEdge),
            Self::Angle { high, wide, wall } => share(high.max(wide) - wall, wall, Held::OneEdge),
            Self::Hat { crown, lip, wall, .. } => {
                share(lip, wall, Held::OneEdge).min(share(crown - wall * 2.0, wall, Held::BothEdges))
            }
            _ => 1.0,
        }
    }
}

/// `moment`'s parts about the strong and the weak axis of `o`.
fn parts(o: &Open, moment: DVec3) -> [f64; 2] {
    // What strains it along `(cos, sin)` turns it about `(sin, −cos)`.
    let (sin, cos) = det::sin_cos(o.turned);
    [(moment.y * sin - moment.z * cos).abs(), (moment.y * cos + moment.z * sin).abs()]
}

/// The stresses of `load` in a member worth `o`.
pub(super) fn stress(o: &Open, load: &JointLoad, material: &Material) -> Stress {
    let over = |m: f64, w: f64| if w > 0.0 { m / w } else { 0.0 };
    let axial = load.axial().value() / o.area;
    let [strong, weak] = parts(o, load.moment);
    let bending = over(strong, o.strong[1]) + over(weak, o.weak[1]);
    let torque = (load.moment.x + o.centre[1] * load.force.y - o.centre[0] * load.force.z).abs();
    let torsion = over(torque * o.thick, o.torsion);
    let warps = o.warping > 1e-9 * o.torsion * o.area;
    let (warped, held) = if warps {
        (torque * o.sectorial * det::sqrt(over_shear(material) / (o.torsion * o.warping)), torque * o.first / o.warping)
    } else {
        (0.0, torsion)
    };
    let shear = det::hypot(over(load.force.y, o.sides[0]), over(load.force.z, o.sides[1] / 1.5));
    let normal = axial.abs() + bending;
    let mises = |sigma: f64, tau: f64| det::sqrt(sigma * sigma + 3.0 * tau * tau);
    let von_mises = mises(normal + warped, held).max(mises(normal, torsion)).max(mises(axial.abs(), shear + torsion));
    Stress {
        axial: Pascals::new(axial),
        bending: Pascals::new(bending),
        torsion: Pascals::new(torsion.max(held)),
        shear: Pascals::new(shear),
        von_mises: Pascals::new(von_mises),
        utilisation: von_mises / material.ultimate_strength.value(),
        yielded: von_mises > material.yield_strength.value(),
    }
}

/// The moment a member worth `o` yields at whole, bent about `axis` (a unit vector) under the share `n` of its axial strength, N·m.
pub(crate) fn plastic_moment(o: &Open, axis: DVec3, n: f64, strength: Pascals) -> f64 {
    let [strong, weak] = parts(o, axis);
    let f = strength.value();
    let part = |share: f64, modulus: f64| if modulus > 0.0 { share / (modulus * f) } else { 0.0 };
    let uses = part(strong, o.strong[2]) + part(weak, o.weak[2]);
    if uses > 0.0 { (1.0 - n).max(0.0) / uses } else { 0.0 }
}

#[cfg(test)]
mod tests;
