//! Bench 4's three diesels in the cold, drawn north of the wood far larger than life: each one's crank, rods, pistons and
//! camshaft at the crank angle its solver has, its flywheel, and its starter's pinion in the ring gear while it cranks
//! (`PLAN.md` §14.2). The panel reads them.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{Bit, Crank, IRON, STEEL, Spin, VEIL, Works};
use kn_shell::{Cast, Dress, Leap, Placed};
use kn_stress::machines::cold::ColdStart;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// How far south of the map's centre they stand, how far apart, and how far over the relief, lab units.
const SOUTH: f64 = 40.0;
const APART: f64 = 14.0;
const RAISE: f64 = 3.0;
/// How long and how tall one is drawn, and how high its crank lies over its bed, lab units.
const SIZE: [f64; 2] = [8.0, 5.0];
const LIES: f64 = 2.4;

/// A piece of the works, by its engine and its place in the list.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize, usize);

/// The works of `engine`, its crank's middle at `at`, in a lab whose clock goes at `speed` of real time.
fn works(engine: &ColdStart, at: DVec3, speed: f64) -> Vec<Bit> {
    let mut out = Works::new(speed);
    let (crank, long) = Crank::of(engine.engine(), SIZE);
    let rate = engine.reading().rpm * core::f64::consts::PI / 30.0;
    let spin = Spin { angle: engine.engine().angle(), rate };
    out.engine(&crank, &Placed::at(at), spin);
    // The flywheel, with the starter's pinion in its ring gear, or drawn back from it.
    let (radius, wide) = (1.9 * crank.stroke, 0.3 * crank.bore);
    let wheel = at + DVec3::X * (0.5 * long + 0.5 * wide);
    out.shaft((wide, radius), IRON, &Placed::at(wheel), spin);
    let cranks = engine.cranks();
    let small = radius / ColdStart::PINION;
    let meshed = if cranks { 0.0 } else { -1.6 * wide };
    let beside = wheel + DVec3::new(meshed, -0.6 * (radius + small), 0.8 * (radius + small));
    let turns = spin.geared(if cranks { -ColdStart::PINION } else { 0.0 });
    out.shaft((wide, small), STEEL, &Placed::at(beside), turns);
    let motor = beside - DVec3::X * (0.9 * wide + 0.5 * crank.bore);
    let case = Shape::cuboid(DVec3::new(crank.bore, 2.6 * small, 2.6 * small));
    out.put(case, VEIL, Placed::at(DVec3::new(wheel.x - 3.0 * wide - 0.5 * crank.bore, motor.y, motor.z)));
    out.bits
}

/// Draws the engines where they are now.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Piece>) {
    let mut parts = Vec::new();
    if let Some(stand) = &lab.stand {
        let grid = lab.storm.weather().grid();
        let half = 0.5 * real(grid.size()) * grid.spacing().value();
        let foot = place(&lab, half, half, ground(&lab, half, half)) + DVec3::new(0.0, RAISE, SOUTH);
        for (n, engine) in stand.engines().enumerate() {
            let foot = foot + DVec3::X * ((real(n) - 1.0) * APART);
            let bed = Bit {
                shape: Shape::cuboid(DVec3::new(SIZE[0] + 3.0, 0.3, 5.0)),
                paint: kn_shell::Paint { rgb: [118, 118, 114], metal: false },
                at: Placed { rotation: DQuat::IDENTITY, ..Placed::at(foot - DVec3::Y * 0.15) },
            };
            let bits = works(engine, foot + DVec3::Y * LIES, clock.relative_speed_f64());
            parts.extend(bits.into_iter().chain([bed]).enumerate().map(|(k, bit)| (Piece(n, k), bit)));
        }
    }
    let bodies = parts.into_iter().map(|(piece, bit)| (piece, bit.at, (bit.shape, bit.paint)));
    cast.show(bodies, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}

#[cfg(test)]
mod tests {
    use kn_units::Kelvin;

    use super::*;

    /// Cranked on a mild day, an engine's works move between any two beats, and its pinion leaves the ring gear once it runs.
    #[test]
    fn the_works_go_round_with_the_crank() {
        let mut stand = kn_stress::weather::Stand::new(Kelvin::from_celsius(5.0).expect("a day"));
        let drawn = |stand: &kn_stress::weather::Stand| {
            let engine = stand.engines().last().expect("an engine");
            (works(engine, DVec3::ZERO, 1.0), engine.cranks())
        };
        let (mut before, _) = drawn(&stand);
        let (mut cranked, mut ran) = (false, false);
        for _ in 0..600 {
            stand.beat();
            let (now, cranks) = drawn(&stand);
            assert_eq!(now.len(), before.len());
            let moved = now.iter().zip(&before).filter(|(a, b)| a.at.rotation != b.at.rotation).count();
            assert!(!cranks || !cranked || moved > 4, "only {moved} pieces moved");
            ran |= cranked && !cranks;
            (before, cranked) = (now, cranks);
        }
        assert!(ran, "never ran by itself");
    }
}
