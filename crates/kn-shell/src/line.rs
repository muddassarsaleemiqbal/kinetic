//! A rope, a wire or a hose drawn along the points it lies on, one straight piece between each two.

use bevy::math::Vec3;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::draw::f32_of;
use crate::{Paint, Placed};

/// A steel wire rope's paint.
pub const WIRE: Paint = Paint { rgb: [70, 72, 76], metal: false };

/// How far a piece is turned about the line, rad: an eighth of a turn.
const ON_EDGE: f64 = core::f64::consts::FRAC_PI_4;

/// The pieces of a line `wide` across along `points`: each where it is, and the shape it stretches, one for all of them, so
/// that a line that pays out changes no mesh. A piece stands on its edge: a rope runs between plates and over beams, and with a
/// flat side to them it would lie in one plane with them at some distance, a thin thing being drawn wider from afar. Two points in one place have no piece between them.
#[must_use]
pub fn pieces(points: &[DVec3], wide: f64) -> Vec<(Placed, Shape)> {
    let shape = Shape::cuboid(DVec3::new(1.0, wide, wide));
    points
        .array_windows()
        .filter_map(|[a, b]| {
            let long = (b - a).length();
            let along = (b - a).normalize_or_zero();
            (long > 1e-6).then(|| {
                let at = Placed::at((a + b) * 0.5)
                    .turned(DQuat::from_rotation_arc(DVec3::X, along) * DQuat::from_rotation_x(ON_EDGE));
                (at.scaled(Vec3::new(f32_of(long), 1.0, 1.0)), shape)
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_joins_its_points() {
        let points = [DVec3::ZERO, DVec3::new(3.0, 4.0, 0.0), DVec3::new(3.0, 4.0, 0.0), DVec3::new(3.0, 4.0, 2.0)];
        let drawn = pieces(&points, 0.02);
        assert_eq!(drawn.len(), 2);
        for ((at, _), [a, b]) in drawn.iter().zip([[points[0], points[1]], [points[2], points[3]]]) {
            let half = at.rotation * DVec3::X * 0.5 * f64::from(at.scale.x);
            assert!((at.position + half - b).length() < 1e-6 && (at.position - half - a).length() < 1e-6, "{at:?}");
        }
    }
}
