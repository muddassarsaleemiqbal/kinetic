//! Grades and vertical curves.

use kn_units::Meters;
use serde::{Deserialize, Serialize};

/// One piece of the profile: a length and the grade where it ends (a tangent when that is the grade it starts at).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Grade {
    /// Its length along the plan.
    pub length: Meters,
    /// The grade `dy/ds` where it ends.
    pub end: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct Placed {
    station: Meters,
    height: Meters,
    grade: f64,
    rate: f64,
}

/// A vertical profile from a starting height and grade.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Profile {
    placed: Vec<Placed>,
    length: Meters,
}

impl Profile {
    /// From height `height` at grade `grade` through `pieces`; `None` when there are none or one is not a positive
    /// length.
    #[must_use]
    pub fn new(height: Meters, grade: f64, pieces: &[Grade]) -> Option<Self> {
        let mut placed = Vec::with_capacity(pieces.len());
        let (mut station, mut y, mut g) = (0.0, height.value(), grade);
        for piece in pieces {
            let l = piece.length.value();
            if l.is_nan() || l <= 0.0 || l.is_infinite() {
                return None;
            }
            let rate = (piece.end - g) / l;
            placed.push(Placed { station: Meters::new(station), height: Meters::new(y), grade: g, rate });
            y += g * l + rate * l * l / 2.0;
            g = piece.end;
            station += l;
        }
        if placed.is_empty() {
            return None;
        }
        Some(Profile { placed, length: Meters::new(station) })
    }

    /// Its length.
    #[must_use]
    pub fn length(&self) -> Meters {
        self.length
    }

    /// The height and the grade at station `station`, clamped to the profile.
    #[must_use]
    pub fn at(&self, station: Meters) -> (Meters, f64) {
        let s = station.value().clamp(0.0, self.length.value());
        let after = self.placed.partition_point(|p| p.station.value() <= s);
        let Some(p) = self.placed.get(after.saturating_sub(1)) else { return (Meters::new(0.0), 0.0) };
        let d = s - p.station.value();
        (Meters::new(p.height.value() + p.grade * d + p.rate * d * d / 2.0), p.grade + p.rate * d)
    }
}
