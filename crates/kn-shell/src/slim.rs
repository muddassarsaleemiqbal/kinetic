//! Nothing drawn thinner than a pixel (`docs/design/look-stability.md`, MS-19; Persson 2012): a bar, a rope or a mast that
//! covers less is hit by some of a pixel's samples in one picture and by none in the next, and a lattice of them boils as
//! the camera moves. A slim shape's mesh is widened across, as far off as it stands, to a little over a pixel.
//!
//! It is not faded for it, as the rule has it for the game: a lab's paints are not see-through. A far lattice looks denser.

use bevy::prelude::*;
use kn_geom::Shape;

use crate::draw::f32_of;
use crate::stage::Placed;

/// What counts as slim: no more than this across on two axes, m.
const SLIM: f64 = 0.4;
/// The least a slim thing covers across, pixels.
const LEAST: f32 = 1.3;
/// How much of its own thickness it keeps over that: two of different thickness, one within the other, widened to the same would lie
/// in one plane and fight for it (MS-6).
const KEPT: f32 = 0.3;

/// The scale under which a thing is as good as gone: `kn_shell::works` leaves a hundredth of it.
const GONE: f32 = 0.02;

/// A slim thing's half extents along its own axes, m. A lab puts one on scenery it spawns itself, which no [`Cast`] sees:
/// without it the rule holds for bodies and not for the posts, rails and masts a bench lays round them.
///
/// [`Cast`]: crate::Cast
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct Slim(Vec3);

impl Slim {
    /// `shape`'s, if it is slim: no more than 0.4 m across on two of its axes.
    #[must_use]
    pub fn of(shape: &Shape) -> Option<Self> {
        let half = shape.local_half_extents();
        let across = half.x + half.y + half.z - half.max_element() - half.min_element();
        (2.0 * across <= SLIM && across > 0.0).then(|| Self(half.as_vec3()))
    }

    /// The scale it is drawn with at `place`, seen from `eye` where a metre away a pixel covers `pixel` m.
    #[must_use]
    pub fn wide(self, place: &Placed, eye: kn_math::DVec3, pixel: f32) -> Vec3 {
        // What turns too fast to be seen is shrunk away, and stays so.
        if place.scale.abs().min_element() < GONE {
            return place.scale;
        }
        // Its near end may be nearer than its middle.
        let away = (f32_of((place.position - eye).length()) - self.0.max_element()).max(0.0);
        let half = (self.0 * place.scale.abs()).max(Vec3::splat(1e-6));
        let least = Vec3::splat(0.5 * LEAST * pixel * away) + KEPT * half;
        place.scale * (least / half).max(Vec3::ONE)
    }
}

/// What a pixel of the camera's picture covers a metre away, m.
#[must_use]
pub fn pixel(camera: Option<&Camera>, projection: Option<&Projection>) -> f32 {
    let high = camera.and_then(Camera::physical_viewport_size).map_or(720.0, |s| s.as_vec2().y);
    let Some(Projection::Perspective(lens)) = projection else { return 0.0 };
    2.0 * (0.5 * lens.fov).tan() / high.max(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_math::DVec3;

    /// A 60 mm bar 4 m long, from 300 m with a 45° lens on 720 lines, where a pixel is 0.345 m wide: drawn 1.3 of them across
    /// and no longer than it is; from 10 m as it is. A crate is never touched.
    #[test]
    fn a_far_bar_covers_a_pixel() {
        let bar = Slim::of(&Shape::cuboid(DVec3::new(4.0, 0.06, 0.06))).unwrap();
        let pixel = 2.0 * 22.5_f32.to_radians().tan() / 720.0;
        let far = bar.wide(&Placed::at(DVec3::Z * 302.0), DVec3::ZERO, pixel);
        assert!((far.x - 1.0).abs() < 1e-6 && (far.y * 0.06 - 1.3 * 0.345 - 0.3 * 0.06).abs() < 2e-3, "{far}");
        let near = bar.wide(&Placed::at(DVec3::Z * 12.0), DVec3::ZERO, pixel);
        assert!(near == Vec3::ONE, "{near}");
        assert!(Slim::of(&Shape::cuboid(DVec3::ONE)).is_none());
    }

    /// A mark on a belt that runs too fast to follow is shrunk to nothing: it does not come back from afar.
    #[test]
    fn what_is_gone_stays_gone() {
        let mark = Slim::of(&Shape::cuboid(DVec3::new(0.02, 0.01, 0.03))).unwrap();
        let place = Placed::at(DVec3::Z * 200.0).scaled(Vec3::new(0.01, 0.01, 1.0));
        assert_eq!(mark.wide(&place, DVec3::ZERO, 1e-3), place.scale);
    }
}
