//! The site of fifty machines: every body of them, its ground as they dig it, and the foreman as a post while the camera is
//! somewhere else.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::Shape;
use kn_shell::camera::Flyer;
use kn_shell::crawler::Crawler;
use kn_shell::land::{Land, Look, Point, Window};
use kn_shell::{Paint, Placed, line};
use kn_stress::lod::{Lies, Stands, Yard, YardPart};
use kn_stress::seen::Crawling;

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
/// How thick a crane's hoist rope is drawn, m.
const ROPE: f64 = 0.03;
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
    let tracks = yard.moving().tracks;
    // A crawler's sprockets are drawn as part of its tracks, and its hull between them.
    let sprocket =
        |p: &YardPart| p.key.0 == 0 && p.key.1.is_some_and(|b| tracks.iter().any(|t| t.sprockets.contains(&b)));
    let on = |p: &YardPart| tracks.iter().find(|t| p.key == (0, Some(t.hull)));
    let part = |p: YardPart| {
        let shape = on(&p).map_or(p.shape, |t| slim(p.shape, t.between()));
        (Mark::Body(p.key), Placed::of(&p.pose), (shape, paint(&p, tint)))
    };
    let parts = yard.parts();
    let mut out: Vec<Drawn> = parts.iter().filter(|p| !sprocket(p)).copied().map(part).collect();
    let under = tracks.iter().filter_map(|t| Some((t, parts.iter().find(|p| p.key == (0, Some(t.hull)))?)));
    let shoes = under.flat_map(|(t, hull)| crawler(t).parts(&hull.pose, t.turned));
    out.extend((0..).zip(shoes).map(|(i, (at, shape, paint))| (Mark::Track(i), at, (shape, paint))));
    for (n, rope) in (0..).zip(yard.ropes()) {
        let pieces = (0..).zip(line::pieces(&rope, ROPE));
        out.extend(pieces.map(|(k, (at, shape))| (Mark::Rope(n, k), at, (shape, line::WIRE))));
    }
    if !rides {
        let post = Shape::Box { half_extents: DVec3::new(0.25, 0.9, 0.25) };
        out.push((Mark::Player, Placed::at(yard.foreman() + DVec3::NEG_Y * 0.1), (post, AMBER)));
    }
    out
}

/// A crawler's hull as drawn, `wide` across: the solver's stands over the tracks as the whole machine does, and would hide them.
fn slim(shape: Shape, wide: f64) -> Shape {
    match shape {
        Shape::Box { half_extents: h } => Shape::cuboid(DVec3::new(2.0 * h.x, 2.0 * h.y, wide)),
        other => other,
    }
}

/// How `on` is drawn.
const fn crawler(on: &Crawling) -> Crawler {
    let Crawling { run, radius, gauge, shoe, bottom, wheels, .. } = *on;
    Crawler { run, radius, gauge, shoe, bottom, wheels }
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
