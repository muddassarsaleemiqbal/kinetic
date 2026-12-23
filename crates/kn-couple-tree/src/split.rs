//! A stem that splits up its grain as it is sawn, half of it left on the stump: a barber's chair.

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{Assembly, BodyDesc, BodyId, Material, Part, Parts, Pose, Shape, World};
use kn_tree::{Felling, Stem};
use kn_units::{Kilograms, Meters};

/// A split up a stem from its back cut.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Splits {
    /// How far it goes over the cut.
    pub far: Meters,
    /// Which way the tree goes (world), level.
    way: DVec3,
    /// The two halves' thickness and area over the stem's and its square, the one that stands first.
    halves: [[f64; 2]; 2],
}

impl Splits {
    pub(crate) fn new(felling: &Felling, far: Meters, way: DVec3) -> Self {
        Self { far, way, halves: felling.halves() }
    }

    /// How far the half that stands lies from the stem's middle towards the fall where the split ends, m.
    pub(crate) fn ahead(&self, stem: &Stem, up: Meters) -> f64 {
        let [[thick, _], _] = self.halves;
        0.5 * (1.0 - thick) * stem.width(up + self.far).value()
    }

    /// The half that stands, as a body, and the size and place of the other in the tree's axes, `foot` at their origin and `leans` their turn.
    pub(crate) fn halves(
        &self,
        world: &mut World,
        stem: &Stem,
        (foot, leans): (DVec3, DQuat),
        up: Meters,
    ) -> Option<(BodyId, (DVec3, Pose))> {
        let high = up.value() + 0.5 * self.far.value();
        let wide = stem.width(Meters::new(high)).value();
        let across = DVec3::Y.cross(self.way);
        // A slab as thick as the half and as wide as gives it its area: its thickness along the fall.
        let size = |[thick, area]: [f64; 2]| DVec3::new(thick * wide, self.far.value(), area / thick * wide);
        let [stands, hangs] = self.halves;
        let square = DQuat::from_mat3(&DMat3::from_cols(self.way, DVec3::Y, -across));
        let front = DVec3::Y * high + self.way * (0.5 * (1.0 - stands[0]) * wide);
        let back = DVec3::Y * high - self.way * (0.5 * (1.0 - hangs[0]) * wide);
        let pose = Pose::new(foot + leans * front, leans * square);
        let body = world.add_body(&BodyDesc::fixed(Shape::cuboid(size(stands)), Material::WOOD, pose)).ok()?;
        Some((body, (size(hangs), Pose::new(back, square))))
    }

    /// `made`, what stands of `stem` over the split, with that other half hanging from it.
    pub(crate) fn hung(stem: &Stem, made: &Assembly, (size, place): (DVec3, Pose)) -> Option<Assembly> {
        let mut parts = made.parts.list().to_vec();
        parts.push(Part::new(Shape::cuboid(size), place.position).turned(place.rotation));
        let half = size.x * size.y * size.z * stem.species.wood().density.value();
        let mass = made.mass.value() + half;
        let centre = (made.centre * made.mass.value() + place.position * half) / mass;
        // `m (r² − r rᵀ)` about the common centre, for each.
        let moved = |m: f64, r: DVec3| {
            (DMat3::from_diagonal(DVec3::splat(r.length_squared())) - DMat3::from_cols(r * r.x, r * r.y, r * r.z)) * m
        };
        let turn = DMat3::from_quat(place.rotation);
        let square = size * size;
        let own = DVec3::new(square.y + square.z, square.z + square.x, square.x + square.y) * (half / 12.0);
        let own = turn * DMat3::from_diagonal(own) * turn.transpose();
        let inertia =
            made.inertia + moved(made.mass.value(), made.centre - centre) + own + moved(half, place.position - centre);
        Some(Assembly { parts: Parts::new(parts)?, mass: Kilograms::new(mass), centre, inertia })
    }
}
