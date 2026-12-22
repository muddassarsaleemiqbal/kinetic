//! A tyre on hard ground that is not even: kerbs, slabs' edges, ledges of rock (`tyres.md` §5.1; Schmeitz 2004; Pacejka
//! 2012, §10.1.3).
//!
//! The tyre feels a step before its middle reaches it: its contour touches the edge ahead, and climbs over it. Each of the
//! tread's four lanes rolls `kn-tyre`'s tandem cams ([`TandemCam`]) over the cells along it, which give the height it rides
//! at and the slope of the road it feels, the push back a kerb gives a wheel. The lanes carry the tyre side by side as
//! springs: one alone on a kerb carries what its share of the tread does.
//!
//! **The profile.** The terrain keeps a height a cell. Between two cells' middles the ground runs straight, except where the
//! drop between them is a step's and no slope's: a good deal more than between the cells beside them. There it is a face,
//! at the cells' border. Heights are read off the field's own slope, so a hillside's cells make no steps.
//!
//! **Hard ground only.** Soil under or ahead of a tyre gives way to it, so its cells stand no higher than the tyre's own
//! floor in it, and it is the soil's laws that hold it (`super::press`).
//!
//! **Walls.** A face up to four fifths of the wheel's radius over its lowest point is climbed. One higher stops it: it pushes
//! the wheel back as far as the wheel's outline is into it.

use kn_math::DVec3;
use kn_terrain::soil_left;
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_tyre::envelope::TandemCam;
use kn_units::Meters;

/// The drop between two cells that may be a face, m, and how many times the drops beside it it must be: a kerb's upstand
/// is one, a rough rock's grain isn't.
const FACE: f64 = 0.015;
const STEEPER: f64 = 2.0;
/// How uneven hard ground must lie to be felt, m: the field's slope is read in whole 40 µm units.
const EVEN: f64 = 2.0 * UNIT.value();
/// The highest a face stands over the wheel's lowest point for the wheel to climb it, over its radius.
const CLIMBS: f64 = 0.8;

/// A wheel over the ground: its centre, its level heading and the way to its right, its free radius and half its patch's
/// length.
#[derive(Clone, Copy, Debug)]
pub(super) struct Wheel {
    pub centre: DVec3,
    pub forward: DVec3,
    pub right: DVec3,
    pub free: f64,
    pub half: Meters,
}

impl Wheel {
    /// The plane its rows stand on where it feels the `road` `(height, slope)` on ground whose field slopes by `slopes` along
    /// and across: a point on it and its normal, the wheel pressed into it by what the cams say. They give the load straight
    /// up, `K (height + r − y)`, whose part along the road's normal is the tyre's own.
    pub(super) fn plane(&self, (height, slope): (f64, f64), [along, across]: [f64; 2]) -> (DVec3, DVec3) {
        let field = (DVec3::Y - self.forward * along - self.right * across).normalize_or(DVec3::Y);
        let normal = (DVec3::Y - self.forward * (along + slope) - self.right * across).normalize_or(DVec3::Y);
        let pressed = (self.free - (self.centre.y - height) * field.y) * libm::sqrt(1.0 + slope * slope);
        (self.centre - normal * (self.free - pressed), normal)
    }
}

/// The road a tyre feels.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Felt {
    /// How high it rides under the wheel's centre, and how steeply it climbs along the heading, over the field's slope; none
    /// where the ground is even.
    pub road: Option<(f64, f64)>,
    /// How far the wheel is into a wall ahead, positive, or behind, negative, m.
    pub wall: f64,
}

/// A stretch of a lane over one cell: from and to where along it, m from under the wheel's centre, and how high it stands
/// there over the field's slope.
struct Stretch {
    from: f64,
    to: f64,
    height: f64,
}

/// What `wheel` feels of `ground` on its lanes, `lanes` to its right, where the field slopes by `slopes` along and across and
/// the soil under the wheel holds it at `floor`.
pub(super) fn felt(ground: &Ground, wheel: &Wheel, lanes: [f64; 4], (slopes, floor): ([f64; 2], f64)) -> Felt {
    let cams = TandemCam::of(Meters::new(wheel.free), wheel.half);
    let lowest = wheel.centre.y - wheel.free;
    let (mut hard, mut low, mut high, mut wall) = (false, f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
    let mut rows = Vec::with_capacity(lanes.len());
    for lane in lanes {
        let mut row = Vec::new();
        for (cell, from, to) in crossed_cells(wheel, lane, cams.reach()) {
            let mid = 0.5 * (from + to);
            let rise = slopes[0] * mid + slopes[1] * lane;
            let solid = i32::try_from(ground.solid_units(cell)).map_or(0.0, f64::from) * UNIT.value() - rise;
            let rigid = soil_left(ground, cell).value() <= 0.0;
            let mut height = if rigid { solid } else { solid.min(floor) };
            if rigid && height > lowest + CLIMBS * wheel.free {
                let into = into(wheel, height, (from, to));
                wall = if into.abs() > wall.abs() { into } else { wall };
                height = row.last().map_or(lowest, |s: &Stretch| s.height).min(lowest);
            } else {
                hard |= rigid;
            }
            (low, high) = (low.min(height), high.max(height));
            row.push(Stretch { from, to, height });
        }
        rows.push(row);
    }
    if !hard || high - low <= EVEN {
        return Felt { road: None, wall };
    }
    let (mut push, mut climb, mut count) = (0.0, 0.0, 0.0);
    for (height, slope) in rows.iter().filter_map(|row| cams.row(&profile(row))) {
        let pressed = (height - lowest).max(0.0);
        (push, climb, count) = (push + pressed, climb + pressed * slope, count + 1.0);
    }
    let road = if push > 0.0 { (lowest + push / count, climb / push) } else { (lowest - wheel.free, 0.0) };
    Felt { road: Some(road), wall }
}

/// The cells the line `lane` to the right of `wheel` crosses within `reach` of it, each with where along it the line comes in
/// and goes out.
fn crossed_cells(wheel: &Wheel, lane: f64, reach: f64) -> Vec<(CellPos, f64, f64)> {
    let start = wheel.centre + wheel.right * lane;
    let border = |at: f64, along: f64, s: f64| {
        // Where the line next leaves the row of cells it is in at `s`.
        if along == 0.0 {
            return f64::INFINITY;
        }
        let cells = (at + along * s) / CELL.value();
        let next = if along > 0.0 { libm::floor(cells + 1e-9) + 1.0 } else { libm::ceil(cells - 1e-9) - 1.0 };
        (next * CELL.value() - at) / along
    };
    let (mut out, mut s) = (Vec::new(), -reach);
    while s < reach {
        let to = border(start.x, wheel.forward.x, s).min(border(start.z, wheel.forward.z, s)).min(reach);
        if to.is_nan() || to <= s {
            break;
        }
        let at = start + wheel.forward * (0.5 * (s + to));
        out.push((CellPos::under(Meters::new(at.x), Meters::new(at.z)), s, to));
        s = to;
    }
    out
}

/// How far `wheel`'s outline is into a wall as high as `height`, which stands on the line from `from` to `to`: positive ahead,
/// negative behind, nothing where it clears it.
fn into(wheel: &Wheel, height: f64, (from, to): (f64, f64)) -> f64 {
    let under = (wheel.centre.y - height).max(0.0);
    let reach = libm::sqrt((wheel.free * wheel.free - under * under).max(0.0));
    if from > 0.0 {
        (reach - from).max(0.0)
    } else if to < 0.0 {
        -(reach + to).max(0.0)
    } else {
        0.0
    }
}

/// The ground along a lane as the cams roll it: straight between the cells' middles, and square at a face.
fn profile(row: &[Stretch]) -> Vec<(f64, f64)> {
    let drop = |i: usize| match row.get(i..i + 2) {
        Some([a, b]) => (b.height - a.height).abs(),
        _ => 0.0,
    };
    let mut out = Vec::with_capacity(3 * row.len() + 2);
    out.extend(row.first().map(|s| (s.from, s.height)));
    for (i, s) in row.iter().enumerate() {
        out.push((0.5 * (s.from + s.to), s.height));
        let Some(next) = row.get(i + 1) else { continue };
        let beside = drop(i + 1).max(if i > 0 { drop(i - 1) } else { 0.0 });
        if drop(i) > FACE + STEEPER * beside {
            out.extend([(s.to, s.height), (s.to, next.height)]);
        }
    }
    out.extend(row.last().map(|s| (s.to, s.height)));
    out
}
