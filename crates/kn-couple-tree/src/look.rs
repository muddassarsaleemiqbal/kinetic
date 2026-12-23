//! What of a tree is seen, for a scene to draw: its stem in the lengths its body has, its crown by its outline and its stump.

use kn_math::{DQuat, DVec3, det};
use kn_physics::{Pose, Shape, World};
use kn_units::Meters;

use crate::raise::{lengths, turned};
use crate::tree::Tree;

/// The steps a conifer's cone is drawn in.
const STEPS: u32 = 5;

/// A part of a tree as it is seen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Look {
    /// A length of its stem.
    Stem,
    /// A part of its crown.
    Crown,
    /// Its stump.
    Stump,
}

impl Look {
    /// Whether it is a part of its crown, which its body has only the weight of.
    #[must_use]
    pub const fn is_crown(self) -> bool {
        matches!(self, Self::Crown)
    }
}

/// The pose `of` in axes that stand at `at`.
pub(crate) fn onto(at: Pose, of: &Pose) -> Pose {
    Pose::new(at.transform_point(of.position), at.rotation * of.rotation)
}

impl Tree {
    /// Its parts as they are seen, each its shape and where it stands; always as many for a tree in the same state.
    #[must_use]
    pub fn seen(&self, world: &World) -> Vec<(Look, Shape, Pose)> {
        let (axes, from) = match self.body_axes() {
            None => (Some(Pose::new(self.planted.foot, turned(self.anchorage.set))), Meters::new(0.0)),
            Some((body, axes, from)) => (world.pose(body).map(|p| onto(p, &axes)), from),
        };
        let Some(axes) = axes else { return Vec::new() };
        // A cylinder and a capsule lie along their own `x`.
        let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let on = |high: f64| onto(axes, &Pose::new(DVec3::Y * high, upright));
        let stem = lengths(&self.planted.stem, [from, self.planted.stem.height])
            .map(|(shape, high)| (Look::Stem, shape, on(high)));
        let crown = self.outline().into_iter().map(|(shape, high)| (Look::Crown, shape, on(high)));
        let stump =
            self.down().and_then(|d| d.stump).and_then(|s| Some((Look::Stump, world.shape(s)?, world.pose(s)?)));
        // What a split left: the half on the stump and the one that went.
        let halves = self.down().and_then(|d| d.split).into_iter().flat_map(|h| {
            let stands = world.shape(h.stands).zip(world.pose(h.stands)).map(|(s, p)| (Look::Stump, s, p));
            let hangs = (Look::Stem, Shape::cuboid(h.hangs.0), onto(axes, &h.hangs.1));
            [stands, Some(hangs)].into_iter().flatten()
        });
        stem.chain(crown).chain(stump).chain(halves).collect()
    }

    /// Its crown's outline, each part and how high its middle is: a conifer's cone in steps, another's a long round of as much
    /// frontal area.
    fn outline(&self) -> Vec<(Shape, f64)> {
        let (wood, tall) = (self.planted.stem.species.wood(), self.planted.stem.height.value());
        let (long, area) = (wood.crown[0] * tall, self.crown.area.value());
        let low = tall - long;
        if wood.cone {
            // It ends a little over the stem's tip, so that no two of their faces lie in one plane.
            let step = 1.01 * long / f64::from(STEPS);
            let half = Meters::new(0.5 * step);
            let part = |n: u32| {
                let up = (f64::from(n) + 0.5) / f64::from(STEPS);
                let radius = Meters::new(area / long * (1.0 - up));
                (Shape::Cylinder { half_length: half, radius }, low + 1.01 * up * long)
            };
            return (0..STEPS).map(part).collect();
        }
        // A capsule `long` over all: its radius from `2 r (long − 2 r) + π r² = area`, no more than half its length.
        let k = 4.0 - core::f64::consts::PI;
        let radius = det::min((long - det::sqrt(det::max(long * long - k * area, 0.0))) / k, 0.499 * long);
        let half = Meters::new(0.5 * long - radius);
        vec![(Shape::Capsule { half_length: half, radius: Meters::new(radius) }, low + 0.5 * long)]
    }
}
