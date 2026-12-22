//! Two real profiles, drawn from published numbers: the S1002 wheel and the 60E1 (UIC 60) rail head, and where a track's
//! gauge puts its rails.
//!
//! - **The rail** is arcs of 300, 80 and 13 mm that meet 10.228 and 26.0265 mm either side of the middle, down to 1:20 faces
//!   72 mm apart (DEsolver AB, *GENSYS* documentation, "Creation of a rail profile from a drawing"; the same radii and nearly the
//!   same joints are in appendix A of the thesis below).
//! - **The wheel's flange** is arcs of 13, 20, 12 and 20.5 mm and a face at 70°, joined where appendix B of a thesis at the
//!   Technical University of Denmark joins them (orbit.dtu.dk, file 126118469). The joint of its face and its 20 mm arc is
//!   printed there as 39.376 mm; the two only meet at 39.764.
//! - **The wheel's tread** is given there by polynomials. Here it is eight arcs of this crate's own, fitted to that shape to
//!   within 6 µm, so it can be drawn, worn and turned as any other section.

use core::f64::consts::PI;

use kn_align::{Piece, Plan, Pose};
use kn_units::{Meters, Radians, RadiansPerMeter};
use libm::{asin, cos, sin, sqrt};

use crate::section::Section;

#[cfg(test)]
mod tests;

/// The sections' sampling, m.
const SAMPLE: f64 = 5e-5;
/// How far under the rail's top a track's gauge is measured, m (the thesis above, §2.1).
const GAUGE_AT: f64 = 0.014;
/// How far the tread's outer edge stands from the taping line, and how much smaller the wheel is there, mm.
const EDGE: [f64; 2] = [60.0, 2.635_676];
/// The tread's slope at its outer edge.
const CHAMFER: f64 = 1.0 / 15.0;
/// The S1002 from its outer edge in: where each piece ends across the wheel and its radius, mm; hollow is positive, and none
/// is a straight.
const WHEEL: [(f64, f64); 14] = [
    (32.158, 0.0),
    (21.309, -212.43),
    (11.283, -1198.35),
    (-1.419, 442.96),
    (-13.284, 220.16),
    (-21.746, 115.31),
    (-28.254, 57.53),
    (-31.654, 22.72),
    (-35.0, 13.37),
    (-38.427, 13.0),
    (-39.764, 0.0),
    (-49.663, -20.0),
    (-62.765, -12.0),
    (-70.0, -20.5),
];
/// The 60E1's head from its middle out: where each arc ends and its radius, mm.
const RAIL: [(f64, f64); 3] = [(10.228, 300.0), (26.0265, 80.0), (36.0, 13.0)];
/// How far its faces are drawn down, mm.
const FACE: f64 = 25.0;

/// A line drawn across a section: it goes `way` (1 or −1) in its first axis, climbing at the angle whose sine is `climb`.
struct Pen {
    way: f64,
    climb: f64,
    pieces: Vec<Piece>,
}

impl Pen {
    /// Goes on `across`, mm, on `radius`, mm, climbing more where that is positive, or straight where it is none.
    fn go(&mut self, across: f64, radius: f64) {
        let was = self.climb.clamp(-1.0, 1.0);
        let piece = if radius == 0.0 {
            Piece::Line { length: Meters::new(1e-3 * across / sqrt(1.0 - was * was)) }
        } else {
            self.climb = was + across / radius;
            let turned = asin(self.climb.clamp(-1.0, 1.0)) - asin(was);
            Piece::Arc {
                length: Meters::new(1e-3 * turned * radius),
                curvature: RadiansPerMeter::new(1e3 * self.way / radius),
            }
        };
        self.pieces.push(piece);
    }

    /// What it drew, from `start`, mm.
    fn drawn(self, start: [f64; 2], climb: f64) -> Option<Section> {
        let heading = if self.way < 0.0 { PI - asin(climb) } else { asin(climb) };
        let [x, z] = start.map(|v| Meters::new(1e-3 * v));
        Section::new(&Plan::new(Pose { x, z, heading: Radians::new(heading) }, &self.pieces)?, Meters::new(SAMPLE))
    }
}

/// A new S1002 wheel of rolling radius `radius`, from its tread's edge to its flange's back. `None` for a radius that is not
/// positive.
#[must_use]
pub fn s1002(radius: Meters) -> Option<Section> {
    let r = 1e3 * radius.value();
    if r.is_nan() || r <= 0.0 {
        return None;
    }
    let climb = CHAMFER / sqrt(1.0 + CHAMFER * CHAMFER);
    let mut pen = Pen { way: -1.0, climb, pieces: Vec::new() };
    let [mut at, less] = EDGE;
    for (end, radius) in WHEEL {
        pen.go(at - end, radius);
        at = end;
    }
    pen.drawn([EDGE[0], r - less], climb)
}

/// A new 60E1 rail's head, its top at the origin.
#[must_use]
pub fn rail_60e1() -> Option<Section> {
    // Where it stands and how it climbs at its left face's foot, going back out from its top.
    let (mut climb, mut at, mut down) = (0.0, 0.0, 0.0);
    for (end, radius) in RAIL {
        let next: f64 = climb + (end - at) / radius;
        down += radius * (sqrt(1.0 - climb * climb) - sqrt(1.0 - next * next));
        (climb, at) = (next, end);
    }
    let across = FACE * sqrt(1.0 - climb * climb) / climb;
    let mut pen = Pen { way: 1.0, climb, pieces: Vec::new() };
    pen.go(across, 0.0);
    let ends = [0.0, RAIL[0].0, RAIL[1].0, RAIL[2].0];
    let arcs = || ends.windows(2).zip(RAIL).filter_map(|(w, (_, r))| Some((w.last()? - w.first()?, r)));
    arcs().rev().chain(arcs()).for_each(|(across, radius)| pen.go(across, -radius));
    pen.go(across, 0.0);
    pen.drawn([-at - across, -down - FACE], climb)
}

/// How far from the track's middle the head centre line of `rail` stands, leaning in by `incline`, for its inner face to be half
/// `gauge` away 14 mm under its top; `None` for a rail not that deep.
#[must_use]
pub fn rail_at(rail: &Section, gauge: Meters, incline: Radians) -> Option<Meters> {
    let (c, s) = (cos(incline.value()), sin(incline.value()));
    let leaning = || rail.points().iter().map(|&[v, h]| [v * c - h * s, v * s + h * c]);
    let top = leaning().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    let face = leaning().filter(|p| p[1] >= top - GAUGE_AT).map(|p| p[0]).fold(f64::INFINITY, f64::min);
    let deep = leaning().any(|p| p[1] < top - GAUGE_AT);
    (deep && face.is_finite()).then(|| Meters::new(0.5 * gauge.value() - face))
}
