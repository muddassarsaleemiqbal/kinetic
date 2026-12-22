//! A length of lattice boom or mast by the crane codes' method (§1.1): one load on a section of it, from how much of its
//! faces is steel and how far the windward face shields the leeward, in place of one load on every tube.
//!
//! By ISO 4302:1981 (§5.2, tables 2 and 3; FEM 1.001, T.2.2.4.1; EN 13001-2:2014 has the same form), wind of dynamic
//! pressure `q` square on a face of solid area `A` and solidity `φ = A / (B L)` loads the section with
//!
//! ```text
//! F = q A C (1 + η(a/B, φ))      C = 1.7 flat-sided, 1.2 round below the drag crisis
//! F = q A · 1.4                  round past it, at D V over 6 m²/s
//! ```
//!
//! `B` the face's breadth and `a` the distance to the face behind it. The shielding factor `η` is table 3, read in
//! straight lines between its entries.
//!
//! - **The crisis** is the code's step at `D V = 6 m²/s`, a Reynolds number of 4·10⁵. Taken as a step it would shake a
//!   boom in a steady wind near it, so the two loads are joined as the lone cylinder's are ([`Cylinder`]), each tube
//!   size by its own Reynolds number.
//! - **Wind from between two faces:** each pair takes its share `cos²β` and `sin²β`, and the whole is raised by
//!   `1 + 0.2 sin² 2β`, the form of EN 1993-3-1 (annex B.2.2) with ISO 4302's 1.2 into a corner.
//! - **Wind along the boom** loads nothing here: the velocity across the axis alone counts, as for every rod (the
//!   code's `sin² θ`). The battens' drag end-on, which the code leaves out too, is a small part of a boom's.
//! - The section turns no wind aside (no lift) and its force acts at its centre.

use kn_math::{DVec3, det};
use kn_units::{Meters, SquareMeters};

use super::{Cylinder, Flow, Wrench};

/// The load coefficients of ISO 4302's table 2 for square lattice towers: flat-sided members and round ones below the
/// crisis, each times `1 + η`, and round ones past it, both faces together.
const FLAT: f64 = 1.7;
/// See [`FLAT`].
const ROUND: f64 = 1.2;
/// See [`FLAT`].
const PAST: f64 = 1.4;
/// How much more wind into a corner loads the section than wind on a face.
const CORNER: f64 = 0.2;
/// Table 3's rows, the spacing ratio `a/B`.
const SPACING: [f64; 6] = [0.5, 1.0, 2.0, 4.0, 5.0, 6.0];
/// Table 3's columns, the solidity `φ`.
const SOLIDITY: [f64; 6] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6];
/// Table 3, the shielding factor `η`, by spacing and solidity.
const SHIELD: [[f64; 6]; 6] = [
    [0.75, 0.40, 0.32, 0.21, 0.15, 0.10],
    [0.92, 0.75, 0.59, 0.43, 0.25, 0.10],
    [0.95, 0.80, 0.63, 0.50, 0.33, 0.20],
    [1.00, 0.88, 0.76, 0.66, 0.55, 0.45],
    [1.00, 0.95, 0.88, 0.81, 0.75, 0.68],
    [1.00, 1.00, 1.00, 1.00, 1.00, 1.00],
];
/// Below this squared speed nothing is loaded, (m/s)².
const STILL: f64 = 1e-12;

/// One face's steel by what it is made of: the area it shows square on, as flat-sided members and as round tubes of up
/// to two sizes, chords and lacing.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Steel {
    /// Flat-sided members' area.
    pub flat: SquareMeters,
    /// Round tubes' area and their diameter.
    pub round: [(SquareMeters, Meters); 2],
}

impl Steel {
    /// All of it.
    #[must_use]
    pub fn area(&self) -> SquareMeters {
        self.round.iter().fold(self.flat, |sum, (a, _)| sum + *a)
    }
}

/// A length of a four-chord lattice, in body axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lattice {
    /// Its centre, where its force acts.
    pub centre: DVec3,
    /// Its unit axis.
    pub axis: DVec3,
    /// The unit normal of its first pair of faces, across the axis.
    pub face: DVec3,
    /// Its length.
    pub length: Meters,
    /// The distance between its first pair of faces, which is the second pair's breadth, and between its second pair.
    pub width: [Meters; 2],
    /// One face's steel in each pair.
    pub steel: [Steel; 2],
}

/// How much of the load on the windward face the face behind it takes (ISO 4302's `η`), `spacing` its distance over the
/// faces' breadth, at solidity `solidity`.
#[must_use]
pub fn shielding(spacing: f64, solidity: f64) -> f64 {
    let (i, u) = between(&SPACING, spacing);
    let (j, v) = between(&SOLIDITY, solidity);
    let at = |i: usize, j: usize| SHIELD.get(i).and_then(|r| r.get(j)).copied().unwrap_or(1.0);
    let row = |i: usize| at(i, j) + (at(i, j + 1) - at(i, j)) * v;
    row(i) + (row(i + 1) - row(i)) * u
}

/// The entry of `marks` at or below `x`, short of the last, and how far `x` is on from it to the next; held at the ends.
fn between(marks: &[f64; 6], x: f64) -> (usize, f64) {
    let i = marks.iter().skip(1).take(4).filter(|m| **m <= x).count();
    let (a, b) = (marks.get(i).copied().unwrap_or(0.0), marks.get(i + 1).copied().unwrap_or(1.0));
    (i, det::clamp((x - a) / (b - a), 0.0, 1.0))
}

impl Lattice {
    /// The solidity `φ` of the first or second pair's faces.
    #[must_use]
    pub fn solidity(&self, pair: usize) -> f64 {
        let area = self.steel.get(pair).map_or(0.0, |s| s.area().value());
        let breadth = self.width.get(1 - pair.min(1)).map_or(0.0, |w| w.value());
        area / det::max(breadth * self.length.value(), 1e-9)
    }

    /// The share of its load that a face of the first or second pair takes when it is behind the other.
    #[must_use]
    pub fn shielded(&self, pair: usize) -> f64 {
        let at = |k: usize| self.width.get(k).map_or(0.0, |w| w.value());
        shielding(at(pair.min(1)) / det::max(at(1 - pair.min(1)), 1e-9), self.solidity(pair))
    }

    /// The drag area `F / q` of the wind square on the first or second pair at `speed`, in air of kinematic viscosity
    /// `viscosity`, m².
    fn square_on(&self, pair: usize, speed: f64, viscosity: f64) -> f64 {
        let Some(steel) = self.steel.get(pair) else { return 0.0 };
        let both = 1.0 + self.shielded(pair);
        steel.round.iter().fold(steel.flat.value() * FLAT * both, |sum, (area, diameter)| {
            let past = Cylinder::crisis(speed * diameter.value() / viscosity);
            sum + area.value() * (ROUND * both + (PAST - ROUND * both) * past)
        })
    }

    /// The air's force on the section and its moment about the body's origin.
    #[must_use]
    pub fn loads(&self, flow: &Flow) -> Wrench {
        let v = flow.air - flow.spin.cross(self.centre);
        let across = v - self.axis * v.dot(self.axis);
        let speed2 = across.length_squared();
        if speed2 <= STILL {
            return Wrench::default();
        }
        let speed = det::sqrt(speed2);
        let viscosity = det::max(flow.viscosity.value(), 1e-12) / det::max(flow.density.value(), 1e-12);
        let cos = across.dot(self.face) / speed;
        let first = det::clamp(cos * cos, 0.0, 1.0);
        // `sin² 2β = 4 cos²β sin²β`.
        let corner = 1.0 + CORNER * 4.0 * first * (1.0 - first);
        let area = first * self.square_on(0, speed, viscosity) + (1.0 - first) * self.square_on(1, speed, viscosity);
        let force = across * (0.5 * flow.density.value() * speed * area * corner);
        Wrench { force, moment: self.centre.cross(force) }
    }
}

#[cfg(test)]
mod tests;
