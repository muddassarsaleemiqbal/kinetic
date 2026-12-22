//! Several parts welded into one body: the shapes it collides as, and their mass, centre of mass and inertia combined
//! (`damage-wear-structure.md` §3: a group's mass is its parts').

use kn_geom::{Part, Parts};
use kn_math::{DMat3, DQuat, DVec3};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms};

use crate::{MassProperties, Material, Pose, spatial};

/// Several parts as one rigid body, in the axes their places are given in.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Assembly {
    /// The parts.
    pub parts: Parts,
    /// Their mass summed.
    pub mass: Kilograms,
    /// Their centre of mass.
    pub centre: DVec3,
    /// Their inertia about it, along those axes, kg·m²: symmetric and positive definite.
    pub inertia: DMat3,
}

impl Assembly {
    /// The parts, each solid of its material; one inside another counts twice. `None` where [`Parts::new`] refuses them
    /// or their mass is nothing.
    #[must_use]
    pub fn of(parts: &[(Part, Material)]) -> Option<Self> {
        let whole = Parts::new(parts.iter().map(|p| p.0).collect())?;
        let each = parts.iter().map(|(p, material)| {
            let own = MassProperties::of(&p.shape, material);
            let [x, y, z] = own.inertia.map(KilogramMetersSquared::value);
            let r = DMat3::from_quat(p.turn);
            (own.mass.value(), p.at, r * DMat3::from_diagonal(DVec3::new(x, y, z)) * r.transpose())
        });
        let (mass, centre, inertia) = combined(each)?;
        Some(Self { parts: whole, mass: Kilograms::new(mass), centre, inertia })
    }

    /// The same body seen from its own centre of mass along its principal axes, and that frame's pose in the axes it was
    /// given in: what a body made of it stands on. One already there comes back as it is.
    #[must_use]
    pub fn settled(&self) -> (Self, Pose) {
        let (principal, axes) = kn_math::symmetric_eigen(self.inertia);
        let turn = DQuat::from_mat3(&axes).normalize();
        let parts = self.parts.seen_from(self.centre, turn);
        let own = Self { parts, centre: DVec3::ZERO, inertia: DMat3::from_diagonal(principal), ..self.clone() };
        (own, Pose::new(self.centre, turn))
    }

    /// Its mass and the inertia along its axes, as a body centred on it with principal axes has them
    /// ([`Assembly::settled`]).
    #[must_use]
    pub fn properties(&self) -> MassProperties {
        let i = self.inertia;
        let inertia = [i.x_axis.x, i.y_axis.y, i.z_axis.z].map(KilogramMetersSquared::new);
        MassProperties { mass: self.mass, inertia, volume: CubicMeters::new(self.parts.volume().value()) }
    }
}

/// Masses at points with inertias about them, all along the same axes, as one: the mass, its centre and the inertia about
/// it, by the parallel-axis theorem `m (|d|² E − d dᵀ)` (Meriam and Kraige, *Engineering Mechanics: Dynamics*, section
/// 7/7). `None` for no mass or one that is not finite.
#[must_use]
pub fn combined(each: impl Iterator<Item = (f64, DVec3, DMat3)> + Clone) -> Option<(f64, DVec3, DMat3)> {
    let mass: f64 = each.clone().map(|(m, _, _)| m).sum();
    if !(mass.is_finite() && mass > 0.0) {
        return None;
    }
    let centre = each.clone().fold(DVec3::ZERO, |c, (m, at, _)| c + at * m) / mass;
    let inertia = each.fold(DMat3::ZERO, |sum, (m, at, own)| sum + own + steiner(at - centre) * m);
    Some((mass, centre, inertia))
}

/// A unit mass's inertia at `d` from the axes, `|d|² E − d dᵀ`.
#[must_use]
pub fn steiner(d: DVec3) -> DMat3 {
    DMat3::IDENTITY * d.length_squared() - spatial::outer(d, d)
}

#[cfg(test)]
mod tests {
    use kn_geom::Shape;

    use super::*;

    /// A box cut into eight unequal boxes, seen from a frame askew, is the box: its mass, its centre and its principal
    /// inertias, to rounding, from a frame turned onto its axes.
    #[test]
    fn a_box_put_together_from_its_pieces_weighs_as_the_box() {
        let (size, steel) = (DVec3::new(2.0, 0.6, 1.0), Material::STEEL);
        let whole = MassProperties::of(&Shape::cuboid(size), &steel);
        let askew = Pose::new(DVec3::new(0.4, -1.3, 0.2), DQuat::from_rotation_y(0.7) * DQuat::from_rotation_x(-0.4));
        let cuts = |s: f64| [(-s / 2.0, -s / 8.0), (-s / 8.0, s / 2.0)];
        let mut parts = Vec::new();
        for x in cuts(size.x) {
            for y in cuts(size.y) {
                for z in cuts(size.z) {
                    let (lo, hi) = (DVec3::new(x.0, y.0, z.0), DVec3::new(x.1, y.1, z.1));
                    let at = askew.transform_point((lo + hi) * 0.5);
                    parts.push((Part::new(Shape::cuboid(hi - lo), at).turned(askew.rotation), steel));
                }
            }
        }
        let made = Assembly::of(&parts).unwrap();
        assert!((made.mass.value() / whole.mass.value() - 1.0).abs() < 1e-12);
        assert!((made.centre - askew.position).length() < 1e-12);
        let (own, frame) = made.settled();
        let near = |v: DVec3| {
            let mut v = v.to_array();
            v.sort_by(f64::total_cmp);
            v
        };
        let got = near(DVec3::from_array(own.properties().inertia.map(KilogramMetersSquared::value)));
        let want = near(DVec3::from_array(whole.inertia.map(KilogramMetersSquared::value)));
        assert!(got.iter().zip(want).all(|(g, w)| (g / w - 1.0).abs() < 1e-12), "{got:?} for {want:?}");
        // The box round the parts in that frame is the box, its axes in some order.
        let Shape::Box { half_extents: h } = own.parts.around() else { panic!("not a box") };
        assert!(near(h).iter().zip(near(size * 0.5)).all(|(g, w)| (g - w).abs() < 1e-9), "{h}");
        assert!((frame.position - askew.position).length() < 1e-12);
    }
}
