//! The fronts a deep low carries (`weather-synoptic.md` §2.2; Bjerknes & Solberg 1922): a broad warm front running
//! ahead of the low 30° to the right of its track and a sharp cold front trailing 20° behind the right-hand normal,
//! with the warm sector between them. Each weight crosses its front along ½(1 + tanh(s / w)) and fades with distance
//! from the low as exp(−r² / 2(2R)²). Late in a low's life the cold front has run up on the warm one, from the centre out ([`Placed::occluded`]):
//! over that stretch no warm air is left at the ground, the two fronts' rain falls along one line, and the warm air rides over it aloft. Fronts start on lows deeper than 10 hPa and reach full strength at 30 hPa.

use kn_math::det;

use super::system::{Placed, PressureSystem};

/// The warm front's half-width, m.
const WARM_WIDTH: f64 = 40_000.0;

/// The cold front's half-width, m.
const COLD_WIDTH: f64 = 15_000.0;

/// The warm front's angle right of the track and the cold front's angle behind the right-hand normal.
const WARM_ANGLE: f64 = 30.0;
const COLD_ANGLE: f64 = 20.0;

/// The depths, Pa, at which fronts begin and are full.
const FRONT_START: f64 = 1_000.0;
const FRONT_FULL: f64 = 3_000.0;

/// How strongly each frontal feature holds at a point, each 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FrontWeights {
    /// Inside the warm sector, between the fronts.
    pub warm_sector: f64,
    /// Behind the cold front, in the cold air.
    pub cold_sector: f64,
    /// Under the warm front's rain band, ahead of it.
    pub warm_rain: f64,
    /// Under the cold front's squall band.
    pub cold_rain: f64,
    /// Under the cloud shield far ahead of the warm front.
    pub shield: f64,
    /// Under warm air aloft riding ahead of the warm front.
    pub nose: f64,
    /// Near the low's centre.
    pub centre: f64,
}

impl FrontWeights {
    /// The stronger of each weight in `self` and `other`.
    #[must_use]
    pub fn max(self, other: Self) -> Self {
        Self {
            warm_sector: self.warm_sector.max(other.warm_sector),
            cold_sector: self.cold_sector.max(other.cold_sector),
            warm_rain: self.warm_rain.max(other.warm_rain),
            cold_rain: self.cold_rain.max(other.cold_rain),
            shield: self.shield.max(other.shield),
            nose: self.nose.max(other.nose),
            centre: self.centre.max(other.centre),
        }
    }
}

/// ½(1 + tanh x).
fn step(x: f64) -> f64 {
    0.5 * (1.0 + det::tanh(x))
}

/// exp(−x² / 2).
fn bell(x: f64) -> f64 {
    det::exp(-0.5 * x * x)
}

/// A unit vector `angle` degrees clockwise from `from`.
fn turn(from: (f64, f64), angle: f64) -> (f64, f64) {
    let (sin, cos) = det::sin_cos(-angle.to_radians());
    (cos * from.0 - sin * from.1, sin * from.0 + cos * from.1)
}

/// The weights of `system`'s fronts, placed at `placed`, at (`east`, `north`).
#[must_use]
pub fn weights(system: &PressureSystem, placed: &Placed, east: f64, north: f64) -> FrontWeights {
    let strength = ((-placed.depth - FRONT_START) / (FRONT_FULL - FRONT_START)).clamp(0.0, 1.0);
    if strength <= 0.0 {
        return FrontWeights::default();
    }
    let [ue, un] = placed.moves;
    let length = det::hypot(ue, un);
    let track = if length > 0.0 { (ue / length, un / length) } else { (1.0, 0.0) };
    let warm = turn(track, WARM_ANGLE);
    let cold = turn(track, 90.0 + COLD_ANGLE);
    // Normals pointing into the warm sector: the warm front's clockwise, the cold front's counterclockwise.
    let (warm_normal, cold_normal) = ((warm.1, -warm.0), (-cold.1, cold.0));
    let (dx, dy) = (east - placed.east, north - placed.north);
    let radius = system.radius.value().max(1.0);
    let behind_warm = dx * warm_normal.0 + dy * warm_normal.1;
    // The cold front trails from where it has caught the warm one.
    let (cx, cy) = (dx - placed.occluded * warm.0, dy - placed.occluded * warm.1);
    let ahead_cold = cx * cold_normal.0 + cy * cold_normal.1;
    let reach_warm = step((dx * warm.0 + dy * warm.1 + 0.3 * radius) / (0.2 * radius));
    let reach_cold = step((cx * cold.0 + cy * cold.1 + 0.3 * radius) / (0.2 * radius));
    // The occluded stretch: behind it lies the cold air that has come round, before it the cool air the warm front was lifted off.
    let along = dx * warm.0 + dy * warm.1;
    let grown = det::min(placed.occluded / WARM_WIDTH, 1.0);
    let joined = grown * step(along / COLD_WIDTH) * step((placed.occluded - along) / COLD_WIDTH);
    let come_round = joined * step(behind_warm / COLD_WIDTH);
    let r2 = dx * dx + dy * dy;
    let near = strength * det::exp(-r2 / (8.0 * radius * radius));
    let far = strength * det::exp(-r2 / (18.0 * radius * radius));
    FrontWeights {
        warm_sector: near * step(behind_warm / WARM_WIDTH) * step(ahead_cold / COLD_WIDTH),
        cold_sector: near * det::max(step(-ahead_cold / COLD_WIDTH) * reach_cold * (1.0 - joined), come_round),
        warm_rain: near * bell((behind_warm + 1.5 * WARM_WIDTH) / (1.5 * WARM_WIDTH)) * reach_warm,
        cold_rain: near
            * det::max(bell(ahead_cold / COLD_WIDTH) * reach_cold, 0.5 * joined * bell(behind_warm / COLD_WIDTH)),
        shield: far * bell((behind_warm + 4.0 * WARM_WIDTH) / (3.0 * WARM_WIDTH)) * reach_warm,
        nose: near * bell((behind_warm + 2.0 * WARM_WIDTH) / (2.0 * WARM_WIDTH)) * reach_warm,
        centre: strength * bell(det::sqrt(r2) / (0.5 * radius)),
    }
}
