//! One piece of a plan and where it takes a pose.

use kn_units::{Meters, Radians, RadiansPerMeter};
use libm::{cos, sin};
use serde::{Deserialize, Serialize};

use super::quadrature::displacement;

/// A point in plan with the heading of the curve through it: the tangent is `(cos θ, sin θ)` in `(x, z)`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    /// East-west.
    pub x: Meters,
    /// North-south.
    pub z: Meters,
    /// The heading, from `+x` towards `+z`.
    pub heading: Radians,
}

/// A pose with the curvature there.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    /// Where and which way.
    pub pose: Pose,
    /// The curvature, positive turning from `+x` towards `+z`.
    pub curvature: RadiansPerMeter,
}

impl Sample {
    /// The unit tangent `(cos θ, sin θ)`.
    #[must_use]
    pub fn tangent(&self) -> [f64; 2] {
        let theta = self.pose.heading.value();
        [cos(theta), sin(theta)]
    }

    /// The unit normal the curve turns towards at positive curvature, `(−sin θ, cos θ)`.
    #[must_use]
    pub fn normal(&self) -> [f64; 2] {
        let theta = self.pose.heading.value();
        [-sin(theta), cos(theta)]
    }
}

/// A piece of horizontal alignment.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Piece {
    /// A straight.
    Line {
        /// Its length.
        length: Meters,
    },
    /// A circular arc of constant curvature `1/R`.
    Arc {
        /// Its length.
        length: Meters,
        /// Its curvature.
        curvature: RadiansPerMeter,
    },
    /// An Euler clothoid, its curvature linear in `s` from `start` to `end`.
    Clothoid {
        /// Its length.
        length: Meters,
        /// The curvature where it begins.
        start: RadiansPerMeter,
        /// The curvature where it ends.
        end: RadiansPerMeter,
    },
}

/// `sin u / u`, its series below where the quotient loses digits.
fn sinc(u: f64) -> f64 {
    if u.abs() < 1e-4 { 1.0 - u * u / 6.0 } else { sin(u) / u }
}

impl Piece {
    /// Its length.
    #[must_use]
    pub fn length(&self) -> Meters {
        match *self {
            Piece::Line { length } | Piece::Arc { length, .. } | Piece::Clothoid { length, .. } => length,
        }
    }

    /// The curvature where it begins and its rate along it.
    fn curvature_and_rate(&self) -> (f64, f64) {
        match *self {
            Piece::Line { .. } => (0.0, 0.0),
            Piece::Arc { curvature, .. } => (curvature.value(), 0.0),
            Piece::Clothoid { length, start, end } => {
                let l = length.value();
                let rate = if l > 0.0 { (end.value() - start.value()) / l } else { 0.0 };
                (start.value(), rate)
            }
        }
    }

    /// The sample at `s` along it (clamped to the piece) from a start pose `from`.
    #[must_use]
    pub fn at(&self, from: Pose, s: Meters) -> Sample {
        let s = s.value().clamp(0.0, self.length().value().max(0.0));
        let (k0, rate) = self.curvature_and_rate();
        let theta0 = from.heading.value();
        let (dx, dz) = if rate == 0.0 {
            // The chord of an arc (a straight at zero curvature): s sinc(κs/2) along the mean heading.
            let half = k0 * s / 2.0;
            let chord = s * sinc(half);
            (chord * cos(theta0 + half), chord * sin(theta0 + half))
        } else {
            displacement(s, theta0, k0, rate)
        };
        Sample {
            pose: Pose {
                x: from.x + Meters::new(dx),
                z: from.z + Meters::new(dz),
                heading: Radians::new(theta0 + k0 * s + rate * s * s / 2.0),
            },
            curvature: RadiansPerMeter::new(k0 + rate * s),
        }
    }
}
