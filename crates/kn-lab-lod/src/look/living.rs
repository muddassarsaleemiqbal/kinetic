//! Bench 5's town of cars: each carriageway a bar, each car a box in its tier's colour, its player a post while they
//! go their own way, and in L5 the road train a bar its length.

use bevy::prelude::*;
use kn_shell::draw::f32_of;
use kn_shell::{Paint, Placed};
use kn_stress::lod::{Everything, LivingTown};

use super::{AMBER, BLUE, CUBE, CYAN, Drawn, GREEN, GREY, Mark, Tint, WHITE};
use crate::sim::{SCALE, placed};

/// A carriageway's height and width, a car's sizes, the player's, and the train's, lab units: a car is drawn three
/// times its size, to be seen from a height.
const LAY: f32 = 0.1;
const WIDE: f32 = 0.8;
const CAR: Vec3 = Vec3::new(1.6, 0.5, 0.6);
const PLAYER: Vec3 = Vec3::new(0.6, 4.0, 0.6);
const TRAIN: Vec3 = Vec3::new(10.0, 0.6, 0.6);

/// The paint of what is at `tier`: by it, or by how often it is stepped.
const fn paint(tier: usize, tint: Tint) -> Paint {
    match (tint, tier) {
        (Tint::State, _) => WHITE,
        (_, 0) => GREEN,
        (_, 1) => CYAN,
        (_, 2) => AMBER,
        (Tint::Tier, _) => BLUE,
        _ => GREY,
    }
}

/// Every mark of `town`, its player's where they go their own way.
pub(super) fn marks(town: &LivingTown, tint: Tint, drives: bool) -> Vec<Drawn> {
    let map = town.map();
    let mut out = Vec::new();
    for (k, [a, b]) in map.streets.iter().enumerate() {
        let (east, north) = ((b.0 - a.0).abs() * SCALE, (b.1 - a.1).abs() * SCALE);
        let middle = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
        let size = Vec3::new(f32_of(east).max(WIDE), LAY, f32_of(north).max(WIDE));
        out.push((Mark::Street(k), Placed::at(placed(middle, 0.0)).scaled(size), (CUBE, GREY)));
    }
    for (k, ([x, y, z], way, tier)) in map.cars.into_iter().enumerate() {
        let long = if way.0.abs() > way.1.abs() { CAR } else { Vec3::new(CAR.z, CAR.y, CAR.x) };
        let at = placed((x, y), z + 4.0);
        out.push((Mark::Post(k), Placed::at(at).scaled(long), (CUBE, paint(tier, tint))));
    }
    if let Some(p) = town.player().filter(|_| drives) {
        out.push((Mark::Player, Placed::at(placed(p.place, 20.0)).scaled(PLAYER), (CUBE, WHITE)));
    }
    out
}

/// Every mark of L5: its town's, and its road train behind its cab.
pub(super) fn all(scene: &Everything, tint: Tint) -> Vec<Drawn> {
    let mut out = marks(scene.town(), tint, true);
    let (cab, tier) = (scene.cab(), scene.reading().train.tier);
    let middle = (cab.0 - 0.5 * f64::from(TRAIN.x) / SCALE, cab.1);
    out.push((Mark::Breaker(0), Placed::at(placed(middle, 4.0)).scaled(TRAIN), (CUBE, paint(tier, tint))));
    out
}
