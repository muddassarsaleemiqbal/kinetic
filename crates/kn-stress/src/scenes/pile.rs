//! Scene H: 10,000 loose wooden boxes (1 m) settling into a pile, at scale 1, in four loose layers; `k` times as
//! many at scale `k`. The world steps at the core's default, 240 Hz with one substep, four steps a frame (it stepped at
//! 60 Hz with four substeps, one step a frame, until round 12), and finds its contacts once a frame, with the frame's
//! margin (`detect_steps` 4, and sooner when a box leaves its bounds; decisions §29): the physics bench's
//! ten-thousand-box pile (`kn-physics` example `bench`, `docs/decisions.md` entries 6-8).

use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Shape, World};

use crate::Stage;
use crate::composite::{Composite, Part};
use crate::rig::cuboid;

/// Boxes at scale 1, and layers.
const BOXES: u32 = 10_000;
const LAYERS: u32 = 4;

/// The pile as a part: it has no controls.
struct Pile {
    boxes: usize,
}

impl Part for Pile {
    fn control(&mut self, _: &mut Stage, _: f64, _: u64) -> bool {
        false
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        (self.boxes, 0, 0, 0)
    }
}

/// Scene H at scale `k`: `10,000 k` boxes in four loose layers 1.1 m apart and 1.05 m up.
#[must_use]
pub fn scene(k: u32) -> Composite {
    let mut world = World::new(kn_physics::Settings { detect_steps: 4, ..kn_physics::Settings::default() });
    // The ground is within every real-world range: nothing to refuse.
    let _ = world.add_body(&BodyDesc::fixed(
        cuboid(800.0, 1.0, 800.0),
        Material::CONCRETE,
        Pose::at(DVec3::new(0.0, -0.5, 0.0)),
    ));
    let n = BOXES * k.max(1);
    let per_layer = n.div_ceil(LAYERS);
    let mut side = 1;
    while side * side < per_layer {
        side += 1;
    }
    let half = f64::from(side) * 0.55;
    let mut boxes = 0;
    'fill: for y in 0..LAYERS {
        for i in 0..side {
            for j in 0..side {
                if boxes == usize::try_from(n).unwrap_or(usize::MAX) {
                    break 'fill;
                }
                let at = DVec3::new(f64::from(i) * 1.1 - half, 0.5 + f64::from(y) * 1.05, f64::from(j) * 1.1 - half);
                let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::WOOD, Pose::at(at));
                boxes += usize::from(world.add_body(&desc).is_ok());
            }
        }
    }
    Composite::new(Stage::new(world), vec![Box::new(Pile { boxes })], 4)
}
