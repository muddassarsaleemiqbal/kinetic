//! Where the driver goes: ISO 3888's cones, ISO 4138's circle, or straight on. The road's plane is `x` ahead and `z`
//! to the right; a course's left is `−z`.

/// The circle's radius, m: the bench's 50 m skidpad.
pub(super) const RADIUS: f64 = 50.0;

/// A lane change's layout: its sections' lengths, the way in, the swerve out, the side lane, the swerve back and the
/// way out, m; each lane's width as a multiple of the vehicle's and what is added, m; the last lane's least width; and
/// the side lane's place, from the first lane's left edge to its own right one, m.
struct Layout {
    sections: [f64; 5],
    widths: [(f64, f64); 3],
    least: f64,
    offset: f64,
    line: Line,
}

/// The line a driver takes: where along the course, m from its first cones, each swerve begins and ends, a half cosine
/// between; and how far its ends lie off the lanes, m: right of the first lane's middle, and past brushing the side
/// lane's right cones and the last lane's left ones. Found by a search for the gentlest line that takes a vehicle of
/// the class through without touching a cone.
struct Line {
    swerves: [[f64; 2]; 2],
    hugs: [f64; 3],
}

/// ISO 3888-2:2011's obstacle avoidance, for cars and pickups.
const SEVERE: Layout = Layout {
    sections: [12.0, 13.5, 11.0, 12.5, 12.0],
    widths: [(1.1, 0.25), (1.0, 1.0), (1.3, 0.25)],
    least: 3.0,
    offset: 1.0,
    line: Line { swerves: [[8.8, 30.5], [31.0, 53.0]], hugs: [0.06, 0.62, 0.45] },
};
/// ISO 3888-1:1999's double lane change, longer and gentler, its side lane 3.5 m over: the truck's.
const DOUBLE: Layout = Layout {
    sections: [15.0, 30.0, 25.0, 25.0, 30.0],
    widths: [(1.1, 0.25), (1.2, 0.25), (1.3, 0.25)],
    least: 0.0,
    offset: 3.5,
    line: Line { swerves: [[11.0, 48.0], [66.0, 100.0]], hugs: [0.0, 0.25, 0.3] },
};
/// The run to the first cone from where the vehicle starts, m.
pub(super) const RUN: f64 = 30.0;
/// Between two cones along a lane, m.
const CONES: f64 = 3.0;

/// One lane between cones: where it begins and ends along `x`, and its left and right edges across `z`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lane {
    /// Its ends along `x`, m.
    pub along: [f64; 2],
    /// Its left and right edges, `z`, m.
    pub across: [f64; 2],
}

impl Lane {
    /// Its middle across.
    fn middle(&self) -> f64 {
        0.5 * (self.across[0] + self.across[1])
    }

    /// Its cones, `(x, z)`.
    pub fn cones(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        let [from, to] = self.along;
        let steps = libm::round((to - from) / CONES).max(1.0);
        (0u32..)
            .map(f64::from)
            .take_while(move |i| *i <= steps)
            .flat_map(move |i| self.across.map(|z| [from + (to - from) * i / steps, z]))
    }

    /// Whether a point is between its ends and outside its edges.
    pub(super) fn outside(&self, [x, z]: [f64; 2]) -> bool {
        (self.along[0]..=self.along[1]).contains(&x) && !(self.across[0]..=self.across[1]).contains(&z)
    }
}

/// The three coned lanes of ISO 3888-2, or of the longer ISO 3888-1 where `long`, for a vehicle `width` wide. The
/// first and last lanes' right edges are in line.
#[must_use]
pub fn lanes(width: f64, long: bool) -> [Lane; 3] {
    let layout = if long { DOUBLE } else { SEVERE };
    let [a, b, c, d, e] = layout.sections;
    let [first, side, last] = layout.widths.map(|(times, plus)| times * width + plus);
    let last = last.max(layout.least);
    let right = 0.5 * first;
    // ISO 3888-1 gives its offset between the lanes' right edges, 3888-2 between the edges that face each other.
    let left = if long { right - layout.offset } else { right - first - layout.offset };
    [
        Lane { along: [RUN, RUN + a], across: [right - first, right] },
        Lane { along: [RUN + a + b, RUN + a + b + c], across: [left - side, left] },
        Lane { along: [RUN + a + b + c + d, RUN + a + b + c + d + e], across: [right - last, right] },
    ]
}

/// The line a driver of a vehicle `width` wide takes through `lanes` at `x`, `long` as they were laid ([`Line`]).
pub(super) fn line(lanes: &[Lane; 3], (width, long): (f64, bool), x: f64) -> f64 {
    let Line { swerves: [out, back], hugs: [first, beside, last] } = if long { &DOUBLE.line } else { &SEVERE.line };
    let [way_in, side, way_out] = lanes;
    let swerve = |[from, to]: &[f64; 2], [a, b]: [f64; 2]| {
        let f = ((x - RUN - from) / (to - from)).clamp(0.0, 1.0);
        a + (b - a) * 0.5 * (1.0 - libm::cos(core::f64::consts::PI * f))
    };
    let beside = side.across[1] - 0.5 * width - beside;
    let ends = [way_in.middle() + first, way_out.across[0] + 0.5 * width + last];
    if x - RUN < back[0] { swerve(out, [ends[0], beside]) } else { swerve(back, [beside, ends[1]]) }
}
