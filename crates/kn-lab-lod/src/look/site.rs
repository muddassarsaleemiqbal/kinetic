//! The site of fifty machines: every body of them, its ground as they dig it, and the foreman as a post while the camera is
//! somewhere else.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::Shape;
use kn_shell::camera::Flyer;
use kn_shell::land::{Land, Look, Point, Window};
use kn_shell::{Paint, Placed};
use kn_stress::lod::{Lies, Stands, Yard, YardPart};

use super::{AMBER, BLUE, CYAN, Drawn, GREEN, GREY, Mark, RED, Tint, WHITE};
use crate::sim::Lab;

/// Where the camera starts and what it looks at: over the south-west corner, toward the cranes and the haul road.
pub(super) const EYE: DVec3 = DVec3::new(-40.0, 70.0, 520.0);
pub(super) const MIDDLE: DVec3 = DVec3::new(230.0, 0.0, 300.0);
/// How far under the site what is not of it lies, m: past the bottom of any trench dug there.
pub(super) const UNDER: f64 = 8.0;

/// The ground near the camera, fine, and all of it, coarse and a hand lower so that it shows only past the other's edge.
const NEAR: (f64, f64) = (96.0, 0.5);
const ALL: (f64, f64) = (512.0, 4.0);
const LOWER: f64 = 0.3;
/// The coarse ground is let sink under the fine one's trenches: it is drawn no higher than the deepest point round it, m.
const ROUND: f64 = 2.0;
/// How far round a body the ground it works moves, m.
const BESIDE: f64 = 1.0;

/// The paint of `part`.
const fn paint(part: &YardPart, tint: Tint) -> Paint {
    match (tint, part.stands, part.tier) {
        (Tint::State, Stands::Gauged, _) => RED,
        (Tint::State, Stands::Parked, _) => GREY,
        (Tint::State, Stands::Working, _) => WHITE,
        (Tint::Cadence, ..) | (_, _, 0) => GREEN,
        (_, _, 1) => CYAN,
        (_, _, 2) => AMBER,
        _ => BLUE,
    }
}

/// Every mark of `yard`, the foreman's while the camera does not go with him.
pub(super) fn marks(yard: &Yard, tint: Tint, rides: bool) -> Vec<Drawn> {
    let part = |p: YardPart| (Mark::Body(p.key), Placed::of(&p.pose), (p.shape, paint(&p, tint)));
    let mut out: Vec<Drawn> = yard.parts().into_iter().map(part).collect();
    if !rides {
        let post = Shape::Box { half_extents: DVec3::new(0.25, 0.9, 0.25) };
        out.push((Mark::Player, Placed::at(yard.foreman() + DVec3::NEG_Y * 0.1), (post, AMBER)));
    }
    out
}

/// What lies on top, linear.
const fn colour(lies: Lies) -> [f32; 4] {
    match lies {
        Lies::Rock => [0.10, 0.10, 0.11, 1.0],
        Lies::Bank => [0.05, 0.065, 0.03, 1.0],
        Lies::Cut => [0.16, 0.08, 0.04, 1.0],
        Lies::Loose => [0.22, 0.14, 0.08, 1.0],
    }
}

/// Draws the site's ground: fine round where the camera looks and coarse to its ends, each as it lies in this beat.
pub(crate) fn ground(lab: Res<Lab>, mut land: Land, camera: Query<&Flyer>) {
    let (Some(yard), true) = (lab.site(), lab.drawn) else { return };
    let eye = camera.single().map_or(EYE, |f| f.eye);
    let near: Vec<([f64; 2], f64)> = yard
        .parts()
        .iter()
        .filter(|p| p.key.0 == 0)
        .map(|p| ([p.pose.position.x, p.pose.position.z], p.shape.local_half_extents().length() + BESIDE))
        .collect();
    // In steps, so that the fine ground is not made again for every metre the camera goes.
    let middle = [eye.x, eye.z].map(|x| (x / 16.0).round() * 16.0);
    let of = |(side, quad): (f64, f64), middle| Window { middle, side, quad };
    land.show(0, (of(NEAR, middle), DVec3::ZERO), &near, Look::Beat, |x, z| {
        let (high, lies) = yard.ground(x, z);
        Point { high, colour: colour(lies) }
    });
    land.show(1, (of(ALL, [250.0, 250.0]), DVec3::NEG_Y * LOWER), &near, Look::Beat, |x, z| {
        let least = [(-ROUND, 0.0), (ROUND, 0.0), (0.0, -ROUND), (0.0, ROUND)]
            .iter()
            .fold(yard.ground(x, z).0, |least, (a, b)| least.min(yard.ground(x + a, z + b).0));
        Point { high: least, colour: colour(yard.ground(x, z).1) }
    });
}
