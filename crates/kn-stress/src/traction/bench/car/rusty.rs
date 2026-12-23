//! A vehicle on speed bumps with one front spring whose coat is long gone, driven until it breaks
//! (`kn_couple_traction::Tired`).

use kn_couple_traction::{Plane, Road, RoadPoint, Tired};
use kn_math::DVec3;

use super::build::Car;

/// The spring: the front left.
const WHICH: usize = 0;
/// How many turns of life's each bump here counts for, or the drive would take a year of days.
const PACE: f64 = 20_000.0;
/// The first bump, how far apart they are, how high and how long, m: each an arc of a circle.
const BUMPS: [f64; 4] = [20.0, 14.0, 0.05, 1.5];
/// The last one ends before this, m.
const LAST: f64 = 900.0;

/// What its spring shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Springs {
    /// The share of its life that is gone.
    pub spent: f64,
    /// How many times it has broken: a coil's turns, or a stack's leaves.
    pub broken: u32,
    /// How far apart its two ends are at each front corner, left first, m.
    pub stands: [f64; 2],
}

/// The road with its bumps, on another one.
#[derive(Clone, Copy, Debug)]
pub(super) struct Bumpy {
    pub plane: Plane,
    /// Whether they are there.
    pub bumps: bool,
}

/// Where each bump begins, m.
pub(super) fn bumps() -> impl Iterator<Item = f64> {
    let [first, every, ..] = BUMPS;
    (0_u32..).map(move |n| first + every * f64::from(n)).take_while(|x| *x < LAST)
}

/// A bump's height, length and the radius of its back, m.
pub(super) fn bump() -> [f64; 3] {
    let [_, _, high, long] = BUMPS;
    [high, long, 0.5 * high + long * long / (8.0 * high)]
}

impl Road for Bumpy {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let flat = self.plane.under(at)?;
        let [first, every, ..] = BUMPS;
        let [high, long, round] = bump();
        let along = libm::fmod(at.x - first, every) - 0.5 * long;
        if !self.bumps || at.x < first || at.x > LAST || along > 0.5 * long {
            return Some(flat);
        }
        let up = libm::sqrt(round * round - along * along);
        let point = DVec3::new(at.x, up - (round - high), at.z);
        Some(RoadPoint { point, normal: DVec3::new(along, up, 0.0) / round, ..flat })
    }
}

/// Fits it.
pub(super) fn fit(car: &mut Car) {
    if let Some(corner) = car.corners.get_mut(WHICH) {
        corner.tired = Tired::new(1.0);
        corner.tired.pace = PACE;
    }
}

pub(super) fn reading(car: &Car) -> Option<Springs> {
    let [left, right] = [WHICH, WHICH + 1].map(|n| car.corners.get(n));
    let (left, right) = (left?, right?);
    let stands = [left, right].map(|c| c.sprung.length().value());
    Some(Springs { spent: left.tired.spent, broken: left.tired.broken(), stands })
}
