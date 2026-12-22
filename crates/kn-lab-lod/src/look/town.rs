//! A town: each street a bar, its breaker a block at its head, the vehicles on its posts boxes beside it, the player a
//! post while they drive, and each arc a yellow bolt while it burns.

use bevy::prelude::*;
use kn_shell::draw::f32_of;
use kn_shell::{Paint, Placed, Stage};
use kn_stress::lod::{GridTown, PostKind};

use super::{AMBER, BLUE, CUBE, CYAN, Drawn, GREEN, GREY, Mark, RED, Tint, WHITE};
use crate::sim::{Lab, SCALE, placed};

/// A street's bar's width and height, and a breaker's, a vehicle's and the player's sizes, lab units.
const BAR: f32 = 0.8;
const BREAKER: Vec3 = Vec3::splat(1.6);
const VEHICLE: Vec3 = Vec3::new(2.0, 1.2, 1.2);
const PLAYER: Vec3 = Vec3::new(1.0, 6.0, 1.0);
/// How far beside its street a vehicle stands, m, and an arc's height, m.
const BESIDE: f64 = 20.0;
const BOLT: f64 = 120.0;

/// Every mark of `town`: where it stands and its paint now, the player's while they drive.
pub(super) fn marks(town: &GridTown, tint: Tint, drives: bool) -> Vec<Drawn> {
    let mut out = Vec::new();
    for (k, s) in town.streets().iter().enumerate() {
        let [west, east] = s.ends;
        let middle = (0.5 * (west.0 + east.0), west.1);
        let length = f32_of((east.0 - west.0) * SCALE);
        let paint = match tint {
            Tint::Tier if s.reduced => BLUE,
            Tint::Tier => GREEN,
            Tint::State if s.live => WHITE,
            Tint::State => RED,
            Tint::Cadence => GREY,
        };
        out.push((Mark::Street(k), Placed::at(placed(middle, 5.0)).scaled(Vec3::new(length, BAR, BAR)), (CUBE, paint)));
    }
    for (k, b) in town.breakers().iter().enumerate() {
        let paint = if b.closed { GREEN } else { RED };
        out.push((Mark::Breaker(k), Placed::at(placed(b.at, 5.0)).scaled(BREAKER), (CUBE, paint)));
    }
    for (k, p) in town.posts().iter().enumerate() {
        let beside = (p.at.0, p.at.1 + BESIDE);
        out.push((Mark::Post(k), Placed::at(placed(beside, 5.0)).scaled(VEHICLE), (CUBE, vehicle(p.kind, tint))));
    }
    if drives {
        out.push((Mark::Player, Placed::at(placed(town.player_now(), 30.0)).scaled(PLAYER), (CUBE, AMBER)));
    }
    out
}

/// The paint of a vehicle at a post under `tint`.
const fn vehicle(kind: PostKind, tint: Tint) -> Paint {
    match (tint, kind) {
        (Tint::Cadence, PostKind::Car { every: 1, .. } | PostKind::Set { .. }) => GREEN,
        (Tint::Cadence, PostKind::Car { every: 2..=4, .. }) => CYAN,
        (Tint::Cadence, PostKind::Car { .. }) => AMBER,
        (_, PostKind::Car { on: true, .. } | PostKind::Set { joined: true, .. }) => WHITE,
        _ => GREY,
    }
}

/// Each arc burning now, a crooked bolt down to its line.
pub(crate) fn arcs(lab: Res<Lab>, stage: Res<Stage>, mut lines: Gizmos<'_, '_>) {
    for arc in lab.town().into_iter().flat_map(GridTown::arcs) {
        let (east, north) = arc.0;
        let bolt = [(0.0, 0.0), (8.0, 0.3), (-6.0, 0.6), (0.0, 1.0)]
            .map(|(aside, up)| stage.point(placed((east + aside, north), 5.0 + up * BOLT)));
        lines.linestrip(bolt, Color::srgb(1.0, 0.95, 0.3));
    }
}
