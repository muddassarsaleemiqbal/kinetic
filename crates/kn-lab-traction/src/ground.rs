//! The ground a scene's machines work, as a height field read from the terrain's own surface (solid and loose) round
//! them ([`kn_shell::land`]), as they press and cut it, coloured by the soil at its top.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::camera::Flyer;
use kn_shell::land::{Land, Look, Point, Window};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, CellPos, World as Soil};
use kn_units::Meters;

use crate::palette;
use crate::sim::Lab;

/// Quads along each side of the field, and the most it covers, m.
const QUADS: u32 = 160;
const MOST: f64 = 160.0;
/// The margin round the machines, and the least it covers, m.
const MARGIN: f64 = 8.0;
const LEAST: f64 = 32.0;

/// How far round a body the ground it works moves, m.
const BESIDE: f64 = 0.75;

/// The soil at the top of `cell`: the loose kind with the most lying on it, or the bank's at the depth it is cut to;
/// `None` on bedrock.
fn top_soil(ground: &Soil, cell: CellPos) -> Option<SoilKind> {
    let loose = ground.loose_ticks(cell);
    let most = SoilKind::ALL.iter().zip(loose).filter(|(_, t)| *t > 0).max_by_key(|(_, t)| *t);
    if let Some((kind, _)) = most {
        return Some(*kind);
    }
    let cut = (ground.original_units(cell) - ground.solid_units(cell)).max(0);
    ground.strata(cell).and_then(|s| s.kind_at(cut))
}

/// The square drawn round the bodies at `places` (x, z). Where they spread past [`MOST`], round `focus`.
pub(crate) fn window(places: &[[f64; 2]], focus: [f64; 2]) -> Window {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in places {
        for ((l, h), x) in lo.iter_mut().zip(&mut hi).zip(p) {
            (*l, *h) = (l.min(*x), h.max(*x));
        }
    }
    let ([x0, z0], [x1, z1]) = (lo, hi);
    let side = (x1 - x0).max(z1 - z0) + 2.0 * MARGIN;
    let (middle, side) =
        if side <= MOST { ([0.5 * (x0 + x1), 0.5 * (z0 + z1)], side.max(LEAST)) } else { (focus, MOST) };
    let quad = CELL.value() * libm::ceil(side / f64::from(QUADS) / CELL.value());
    Window { middle, side: quad * f64::from(QUADS), quad }
}

/// Brings the ground up to date after a beat, and draws what of it is new to the camera.
pub(crate) fn follow(lab: Res<Lab>, land: Land, camera: Query<&Flyer>) {
    show(&lab, land, &camera, Look::Beat);
}

/// Draws what of the ground is not drawn yet.
pub(crate) fn draw(lab: Res<Lab>, land: Land, camera: Query<&Flyer>) {
    show(&lab, land, &camera, Look::Missing);
}

fn show(lab: &Lab, mut land: Land, camera: &Query<&Flyer>, look: Look) {
    if !lab.drawn {
        return;
    }
    let eye = camera.single().map_or(DVec3::ZERO, |f| f.eye);
    let focus = lab.rig.subject().unwrap_or(eye);
    for (n, view) in lab.rig.views().iter().enumerate() {
        let Some(ground) = view.soil else { continue };
        let world = view.world;
        let near: Vec<([f64; 2], f64)> = world
            .bodies()
            .filter_map(|b| {
                let shape = world.shape(b).filter(|s| s.volume().value() < 1e5)?;
                let p = world.pose(b)?.position;
                Some(([p.x, p.z], shape.local_half_extents().length() + BESIDE))
            })
            .collect();
        let places: Vec<[f64; 2]> = near.iter().map(|(p, _)| *p).collect();
        let window = window(&places, [focus.x, focus.z]);
        land.show(n, (window, view.aside), &near, look, |x, z| {
            let cell = CellPos::under(Meters::new(x), Meters::new(z));
            let colour = palette::vertex(top_soil(ground, cell).map_or(palette::ROCK, palette::soil));
            Point { high: ground.surface(cell), colour }
        });
    }
}
