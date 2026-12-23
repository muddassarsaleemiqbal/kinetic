//! The site pumps of bench 7 (`PLAN.md` §14.2): each a petrol engine of one cylinder on its frame at the brink of the pit, its crank on
//! the pump's impeller, with its suction hose down to the strainer in the water. Its works are drawn twice their size.

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_physics::Shape;
use kn_shell::works::{Bit, Crank, IRON, STEEL, Spin, Throw, VEIL, Works};
use kn_shell::{Cast, Dress, Leap, Placed};
use kn_terrain_world::{CELL, CellPos, World as Ground};
use kn_units::Meters;

use crate::sim::Lab;

/// How far from its strainer a pump is set, m: past the pit's wall.
const REACH: [f64; 3] = [2.5, 4.0, 6.0];
/// Its engine's speed, rad/s: the 3,600 rev/min a petrol pump of its size runs at.
const RUNS: f64 = 3_600.0 * core::f64::consts::PI / 30.0;
/// Its engine as drawn, m: the bore, stroke and rod of a 163 cm³ one, twice over.
const BORE: f64 = 2.0 * 0.068;
const STROKE: f64 = 2.0 * 0.045;
const ROD: f64 = 2.0 * 0.084;

/// A piece of a pump, by the pump and its place in the list.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize, usize);

/// The middle of `cell`, on the ground.
fn on(ground: &Ground, x: f64, z: f64) -> DVec3 {
    DVec3::new(x, ground.surface(CellPos::under(Meters::new(x), Meters::new(z))), z)
}

/// Where the pump of a strainer at `foot` stands: the lowest ground round it that is a metre over it, so by the pit and not on its spoil;
/// or the highest.
fn stands(ground: &Ground, foot: DVec3) -> DVec3 {
    let round = || {
        REACH
            .into_iter()
            .flat_map(|reach| (0..8).map(move |k| (reach, core::f64::consts::FRAC_PI_4 * f64::from(k))))
            .map(|(reach, way)| {
                let to = foot + DQuat::from_rotation_y(way) * (DVec3::X * reach);
                on(ground, to.x, to.z)
            })
    };
    // To the centimetre, so that of ground all as high the nearest is taken.
    let low =
        round().filter(|p| p.y > foot.y + 1.0).min_by(|a, b| (100.0 * a.y).round().total_cmp(&(100.0 * b.y).round()));
    low.or_else(|| round().max_by(|a, b| a.y.total_cmp(&b.y))).unwrap_or(foot)
}

/// A pump at `at`, turned by `spin`, with its hose down to `foot`.
fn pump(at: DVec3, foot: DVec3, spin: Spin, speed: f64) -> Vec<Bit> {
    let mut out = Works::new(speed);
    let bed = Shape::cuboid(DVec3::new(1.1, 0.06, 0.6));
    out.put(bed, IRON, Placed::at(at + DVec3::Y * 0.05));
    let crank = Placed::at(at + DVec3::new(-0.2, 0.3, 0.0));
    let throws = vec![Throw { along: 0.0, bank: 0.0, turn: 0.0, fires: 0.0 }];
    out.engine(&Crank { bore: BORE, stroke: STROKE, rod: ROD, throws }, &crank, spin);
    // The pump on the crank's end, its case open to the eye.
    let end = Placed::at(crank.position + DVec3::X * 0.42);
    out.shaft((0.07, 0.13), STEEL, &end, spin);
    let case = Shape::cuboid(DVec3::new(0.12, 0.34, 0.03));
    out.put(case, VEIL, Placed::at(end.position - DVec3::Z * 0.17));
    let mouth = end.position + DVec3::X * 0.08;
    let sag = DVec3::new(0.5 * (mouth.x + foot.x), at.y.max(foot.y) + 0.1, 0.5 * (mouth.z + foot.z));
    out.rope(&[mouth, sag, foot + DVec3::Y * 0.15], 0.06);
    let strainer = Shape::Cylinder { radius: Meters::new(0.08), half_length: Meters::new(0.1) };
    out.put(strainer, STEEL, Placed::at(foot + DVec3::Y * 0.09));
    out.bits
}

/// Draws the pumps, running or not.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Piece>, mut turned: Local<f64>) {
    let mut parts = Vec::new();
    if let Some(wells) = lab.site.wells().filter(|_| lab.drawn) {
        *turned = (*turned + RUNS * kn_shell::beat::BEAT.as_secs_f64()).rem_euclid(core::f64::consts::TAU);
        let ground = lab.site.terrain().world();
        for (n, p) in wells.pumps().iter().enumerate() {
            let cell = p.at();
            let middle = |k: i64| (i32::try_from(k).map_or(0.0, f64::from) + 0.5) * CELL.value();
            let foot = on(ground, middle(cell.x), middle(cell.z));
            let spin = if p.on { Spin { angle: *turned, rate: RUNS } } else { Spin { angle: 0.6, rate: 0.0 } };
            let bits = pump(stands(ground, foot), foot, spin, clock.relative_speed_f64());
            parts.extend(bits.into_iter().enumerate().map(|(k, bit)| (Piece(n, k), bit.at, (bit.shape, bit.paint))));
        }
    }
    cast.show(parts, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}
