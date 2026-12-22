//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::camera::Flyer;
use kn_shell::{Cast, Paint, Placed, line};

use crate::sim::Lab;

/// What a scene draws: a body, by its island and its place there, or a piece of a rope, by the rope and its own place.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    Body(usize, usize),
    Rope(usize, usize),
}

/// How thick a rope is drawn, m: a crane's hoist rope.
const ROPE: f64 = 0.03;

/// Frames a scene just built: the camera back and above the box its bodies span (the ground and anything over 100 m
/// left out), looking at its middle. The camera once opened inside the pile.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut camera: Query<&mut Flyer>) {
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    for (_, _, shape, _, pose) in lab.scene.visuals() {
        if shape.volume().value() < 1e6 {
            (lo, hi) = (lo.min(pose.position), hi.max(pose.position));
        }
    }
    if lo.x <= hi.x
        && let Ok(mut flyer) = camera.single_mut()
    {
        let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().max(5.0));
        flyer.aim(middle + DVec3::new(0.0, 0.5 * size, 0.9 * size), middle);
    }
    lab.drawn = true;
}

/// Draws the scene's bodies and its ropes where the solver has them.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Thing>) {
    let bodies = lab.scene.visuals().into_iter().map(|(island, body, shape, material, pose)| {
        (Thing::Body(island, body), Placed::of(&pose), (shape, Paint::of(&material)))
    });
    let ropes = lab.scene.ropes().into_iter().enumerate().flat_map(|(n, points)| {
        let pieces = line::pieces(&points, ROPE).into_iter().enumerate();
        pieces.map(move |(k, (at, shape))| (Thing::Rope(n, k), at, (shape, line::WIRE)))
    });
    cast.show(bodies.chain(ropes), |(shape, paint), wardrobe| Some(wardrobe.plain(shape, paint)));
}
