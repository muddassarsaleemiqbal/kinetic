//! A whole plan: its pieces end to end, looked up by station, and a point's projection onto it.

use kn_units::{Meters, Radians};
use serde::{Deserialize, Serialize};

use super::piece::{Piece, Pose, Sample};

/// A piece placed: where it starts in station and in plan.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct Placed {
    station: Meters,
    start: Pose,
    piece: Piece,
}

/// A horizontal alignment from a start pose.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Plan {
    placed: Vec<Placed>,
    length: Meters,
}

/// A point's foot on the plan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    /// Its station.
    pub station: Meters,
    /// Its offset along the normal there, positive on the side the curve turns to at positive curvature.
    pub offset: Meters,
}

/// Newton steps for a projection; each doubles the digits, so a guess within a piece converges in a few.
const NEWTON: u32 = 12;

impl Plan {
    /// The plan from `start` through `pieces`; `None` when there are none or one is not a positive length.
    #[must_use]
    pub fn new(start: Pose, pieces: &[Piece]) -> Option<Self> {
        let mut placed = Vec::with_capacity(pieces.len());
        let mut station = Meters::new(0.0);
        let mut pose = start;
        for piece in pieces {
            let l = piece.length().value();
            if l.is_nan() || l <= 0.0 || l.is_infinite() {
                return None;
            }
            placed.push(Placed { station, start: pose, piece: *piece });
            pose = piece.at(pose, piece.length()).pose;
            station += piece.length();
        }
        if placed.is_empty() {
            return None;
        }
        Some(Plan { placed, length: station })
    }

    /// Its length.
    #[must_use]
    pub fn length(&self) -> Meters {
        self.length
    }

    /// The stations where its pieces begin, the first zero.
    pub fn stations(&self) -> impl Iterator<Item = Meters> + '_ {
        self.placed.iter().map(|p| p.station)
    }

    /// The sample at station `station`, clamped to the plan.
    #[must_use]
    pub fn sample(&self, station: Meters) -> Sample {
        let s = station.value().clamp(0.0, self.length.value());
        let after = self.placed.partition_point(|p| p.station.value() <= s);
        let here = self.placed.get(after.saturating_sub(1)).or(self.placed.first());
        match here {
            Some(p) => p.piece.at(p.start, Meters::new(s) - p.station),
            None => Sample::default(),
        }
    }

    /// The pose where it ends.
    #[must_use]
    pub fn end(&self) -> Pose {
        self.sample(self.length).pose
    }

    /// The foot of point `(x, z)` nearest station `guess`, by Newton's method on `(p − P(s)) · t(s) = 0`, whose
    /// derivative is `−1 + κ (p − P) · n`. A foot past either end is clamped there.
    #[must_use]
    pub fn project(&self, x: Meters, z: Meters, guess: Meters) -> Projection {
        let mut s = guess.value().clamp(0.0, self.length.value());
        for _ in 0..NEWTON {
            let at = self.sample(Meters::new(s));
            let d = [(x - at.pose.x).value(), (z - at.pose.z).value()];
            let [tx, tz] = at.tangent();
            let [nx, nz] = at.normal();
            let along = d[0] * tx + d[1] * tz;
            let slope = 1.0 - at.curvature.value() * (d[0] * nx + d[1] * nz);
            let step = if slope.abs() > 1e-9 { along / slope } else { along };
            let next = (s + step).clamp(0.0, self.length.value());
            let moved = (next - s).abs();
            s = next;
            if moved <= 1e-13 * self.length.value().max(1.0) {
                break;
            }
        }
        let at = self.sample(Meters::new(s));
        let [nx, nz] = at.normal();
        let offset = (x - at.pose.x).value() * nx + (z - at.pose.z).value() * nz;
        Projection { station: Meters::new(s), offset: Meters::new(offset) }
    }

    /// The largest step in curvature where one piece meets the next: zero for a plan whose curvature is continuous.
    #[must_use]
    pub fn curvature_jump(&self) -> f64 {
        let mut worst: f64 = 0.0;
        for pair in self.placed.windows(2) {
            if let [a, b] = pair {
                let end = a.piece.at(a.start, a.piece.length()).curvature.value();
                let start = b.piece.at(b.start, Meters::new(0.0)).curvature.value();
                worst = worst.max((end - start).abs());
            }
        }
        worst
    }

    /// The heading's total turn from start to end.
    #[must_use]
    pub fn turn(&self) -> Radians {
        let first = self.placed.first().map_or(Radians::new(0.0), |p| p.start.heading);
        self.end().heading - first
    }
}
