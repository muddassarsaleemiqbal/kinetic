//! Four steel ramps at 20°, dry, wet, greased and iced, with a steel, a wooden and a rubber block at the top of each. Dry,
//! all three hold (tan 20° = 0.36 against 0.49 to 0.73); wet, the wooden one goes (0.31); greased, all go, the rubber last;
//! iced, all go at once, the steel ahead.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Film, Material, Pose, Shape};

use crate::look::Look;
use crate::sim::Lab;

/// A ramp's length, thickness and width, m, and its slope, rad.
const RAMP: DVec3 = DVec3::new(6.0, 0.1, 1.6);
const SLOPE: f64 = core::f64::consts::PI / 9.0;
/// A block's side, m.
const SIDE: f64 = 0.3;

/// Each ramp's film and the colour it is drawn in.
const FILMS: [(Film, [u8; 3]); 4] = [
    (Film::DRY, [150, 158, 170]),
    (Film::WET, [84, 104, 132]),
    (Film::GREASED, [112, 88, 52]),
    (Film::ICED, [212, 232, 242]),
];

/// Builds them side by side at `at`, running down along x.
pub(super) fn ramps(lab: &mut Lab, at: DVec3) {
    let turn = DQuat::from_rotation_z(-SLOPE);
    // The foot's lower edge on the ground.
    let (s, c) = kn_math::det::sin_cos(SLOPE);
    let height = 0.5 * (RAMP.x * s + RAMP.y * c);
    for (i, (film, rgb)) in (0_u32..).zip(FILMS) {
        let place = Pose::new(at + DVec3::new(0.0, height, 2.0 * f64::from(i) - 3.0), turn);
        let slab = BodyDesc::fixed(Shape::cuboid(RAMP), Material::STEEL, place);
        let Some(slab) = lab.add(slab, Look::Painted(rgb)) else { return };
        lab.world.set_film(slab, film);
        for (z, material) in [(-0.5, Material::STEEL), (0.0, Material::WOOD), (0.5, Material::RUBBER)] {
            let on = place.compose(&Pose::at(DVec3::new(-RAMP.x / 2.0 + 0.4, (RAMP.y + SIDE) / 2.0, z)));
            lab.add(BodyDesc::dynamic(Shape::cuboid(DVec3::splat(SIDE)), material, on), Look::Plain);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Who holds and who goes after two seconds, as the module's words have it.
    #[test]
    fn each_block_holds_or_slides_as_its_ramp_is() {
        let mut lab = Lab::new();
        ramps(&mut lab, DVec3::ZERO);
        let blocks: Vec<_> = lab.pending.iter().filter(|v| v.look == Look::Plain).skip(1).map(|v| v.body).collect();
        let from: Vec<_> = blocks.iter().map(|&b| lab.world.pose(b).unwrap().position).collect();
        for _ in 0..240 {
            lab.world.step();
        }
        let far = |k: usize| (lab.world.pose(blocks[k]).unwrap().position - from[k]).length();
        let went: Vec<bool> = (0..12).map(|k| far(k) > 0.05).collect();
        assert_eq!(went[..3], [false; 3], "dry");
        assert_eq!(went[3..6], [false, true, false], "wet");
        assert_eq!(went[6..], [true; 6], "greased and iced");
        assert!(far(8) < far(6) && far(6) < far(9), "{} {} {}", far(8), far(6), far(9));
    }
}
