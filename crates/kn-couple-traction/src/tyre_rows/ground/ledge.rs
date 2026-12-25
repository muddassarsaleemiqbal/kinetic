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
//! **Hard ground.** Soil under or ahead of a tyre gives way to it, so its cells stand no higher than the tyre's own floor
//! in it, and it is the soil's laws that hold it (`super::press`).
//!
//! **A packed lip.** Soil packed closer than the tyre presses it, a rolled lift of a road, hardly gives: where it still
//! stands a face over the tyre's floor once the tyre has flattened on it, the tyre climbs it as it climbs a kerb. Taken for a slope of soil, a lip 7 cm
//! high tilted the floor under the tyre by 30° and was pressed out under it (`docs/decisions.md` §943).
//!
//! **From the side.** A lane whose ground stands higher under the wheel's middle than the rim could come down is no lane the
//! tyre rolled up onto: it has slid against a kerb's side. The kerb bears on the sidewall there and pushes the wheel back
//! square to its heading, low down, which is what trips a car over.
//!
//! **Sharp or not.** Hard ground broken out under a tyre leaves a split edge standing beside it, which cuts its side; one that stands as it was laid
//! is a kerb's, rounded (`kn_tyre::gas::Edge`).
//!
//! **Walls.** A face up to four fifths of the wheel's radius over its lowest point is climbed. One higher stops it: it pushes
//! the wheel back as far as the wheel's outline is into it.

use core::ops::Range;

use kn_math::DVec3;
use kn_terrain::{is_rock, pressed_at, yields_to};
use kn_terrain_soil::wetted;
use kn_terrain_world::{CELL, CellPos, Spot, UNIT, Walk, World as Ground};
use kn_tyre::envelope::TandemCam;
use kn_units::{Meters, Pascals, floor};

/// The drop between two cells that may be a face, m, and how many times the drops beside it it must be: a kerb's upstand
/// is one, a rough rock's grain isn't.
pub(super) const FACE: f64 = 0.015;
const STEEPER: f64 = 2.0;
/// How uneven hard ground must lie to be felt, m: the field's slope is read in whole 40 µm units.
const EVEN: f64 = 2.0 * UNIT.value();
/// The most packed soil gives under the edge of a tyre that comes up onto it, over what the same soil gives in its native bank, and how much harder
/// than on the flat the tyre presses there: choices of this design. Rolled to near Proctor's greatest density soil gives under a fifth, and what a
/// roller has pressed more than half as hard again nothing; a rut that a tyre of the same pressure left gives a third or more.
const PACKED: f64 = 0.3;
const EDGE: f64 = 1.5;
/// The highest a face stands over the wheel's lowest point for the wheel to climb it, over its radius.
const CLIMBS: f64 = 0.8;
/// Room for the cells a line across a wheel meets: as many as a wheel 1.2 m high does on the diagonal.
const LINE: usize = 16;

/// A wheel over the ground: its centre, its level heading and the way to its right, its free radius and half its patch's
/// length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Wheel {
    pub centre: DVec3,
    pub forward: DVec3,
    pub right: DVec3,
    pub free: f64,
    pub half: Meters,
    /// How wide its tyre is, m, and how far its rim comes down before it stands on its sidewalls.
    pub width: f64,
    pub travel: f64,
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

/// How a tyre presses soft ground: its tread's width and its ground pressure (`super::support::soft`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Presses {
    pub width: Meters,
    pub pressure: Pascals,
}

impl Presses {
    /// How high the soil at `cell` stands once the tyre has flattened on it, m: down Bekker's virgin curve from the ground as it lay to where it
    /// carries the tyre's ground pressure.
    pub(super) fn stands(self, ground: &Ground, cell: CellPos) -> f64 {
        self.gives(ground, &ground.spot(cell), 1.0)
    }

    /// The same under so many `times` its ground pressure.
    fn gives(self, ground: &Ground, spot: &Spot<'_>, times: f64) -> f64 {
        let solid = bank(spot);
        let datum = solid + pressed_at(spot, self.width).value();
        solid.min(yields_to(ground, spot.cell(), datum, self.width, Pascals::new(times * self.pressure.value())))
    }

    /// How high the soil at `spot` [`Self::stands`], where that is a face over the tyre's `floor` beside it. None
    /// where it gives as its native bank does under the tyre's edge: there the tyre is in its own rut, whose front it presses down as it goes, or
    /// in one that a tyre pressed no harder left.
    pub(super) fn lip(self, ground: &Ground, spot: &Spot<'_>, floor: f64) -> Option<f64> {
        self.holds(ground, spot, floor + FACE)
    }

    /// How high the soil at `spot` [`Self::stands`], where that is over `floor` and it is packed as a lip is.
    pub(super) fn holds(self, ground: &Ground, spot: &Spot<'_>, floor: f64) -> Option<f64> {
        let solid = bank(spot);
        if solid <= floor {
            return None;
        }
        let stands = self.gives(ground, spot, 1.0);
        if stands <= floor {
            return None;
        }
        let kind = spot.kind_at(spot.solid_units())?;
        let edge = Pascals::new(EDGE * self.pressure.value());
        let virgin = wetted(kind, f64::from(spot.moisture()) / 255.0).sinkage(self.width, edge);
        (solid - self.gives(ground, spot, EDGE) <= PACKED * virgin.value()).then_some(stands)
    }
}

/// How high the bank at `spot` stands, m.
fn bank(spot: &Spot<'_>) -> f64 {
    i32::try_from(spot.solid_units()).map_or(0.0, f64::from) * UNIT.value()
}

/// The road a tyre feels.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Felt {
    /// How high it rides under the wheel's centre, and how steeply it climbs along the heading, over the field's slope; none
    /// where the ground is even.
    pub road: Option<(f64, f64)>,
    /// How far the wheel is into a wall ahead, positive, or behind, negative, m.
    pub wall: f64,
    /// Whether any of what it climbs is rock or paving, and not packed soil's lip alone.
    pub rock: bool,
    /// How far a kerb is into its side, positive on its right, m, and how high the middle of what it bears on stands.
    pub side: (f64, f64),
    /// Whether the hard ground under its middle was broken out, which leaves such a kerb's edge sharp.
    pub split: bool,
}

/// A stretch of a lane over one cell: from and to where along it, m from under the wheel's centre, and how high it stands
/// there over the field's slope.
struct Stretch {
    from: f64,
    to: f64,
    height: f64,
    /// How high soil packed too hard for the tyre stands there over its floor beside it.
    firm: Option<f64>,
}

/// What `wheel` feels of `ground` on its lanes, `lanes` to its right, where the field slopes by `slopes` along and across,
/// the soil under the wheel holds it at `floor` and the tyre `presses` its ground so hard.
pub(super) fn felt(
    ground: &Ground,
    wheel: &Wheel,
    lanes: [f64; 4],
    (slopes, floor, presses): ([f64; 2], f64, Presses),
) -> Felt {
    let cams = TandemCam::of(Meters::new(wheel.free), wheel.half);
    let lowest = wheel.centre.y - wheel.free;
    let (mut rock, mut lip, mut wall) = (false, false, 0.0_f64);
    let mut look = Looks::new(ground);
    let mut line = Vec::with_capacity(4 * LINE);
    let side = beside(&mut look, wheel, slopes, &mut line);
    let split = side.0 != 0.0 && broken(ground, wheel);
    line.clear();
    let lines = lanes.map(|lane| {
        let from = line.len();
        crossed_cells(wheel, lane, cams.reach(), &mut line);
        (lane, from..line.len())
    });
    let along = |cells: &Range<usize>| line.get(cells.clone()).unwrap_or(&[]);
    // On soil that stands nowhere over its floor by a face, as nearly every field is, there is nothing to feel.
    let over = |lane: f64, along: f64| slopes[0] * along + slopes[1] * lane;
    let mut smooth = |lane: f64, &(cell, from, to): &Piece| {
        let (stands, rigid) = look.at(cell);
        !rigid && stands <= floor + over(lane, 0.5 * (from + to)) + FACE
    };
    if side.0 == 0.0 && lines.iter().all(|(lane, cells)| along(cells).iter().all(|at| smooth(*lane, at))) {
        return Felt { road: None, wall, rock, side, split };
    }
    let mut rows = Vec::with_capacity(lanes.len());
    for (lane, cells) in lines {
        // What it has slid against carries none of it.
        if side.0 != 0.0 && steep(&mut look, wheel, lane, slopes) {
            continue;
        }
        let mut row = Vec::with_capacity(cells.len());
        for &(cell, from, to) in along(&cells) {
            let mid = 0.5 * (from + to);
            let rise = over(lane, mid);
            let (stands, rigid) = look.at(cell);
            let solid = stands - rise;
            let mut height = if rigid { solid } else { solid.min(floor) };
            if rigid && height > lowest + CLIMBS * wheel.free {
                let into = into(wheel, height, (from, to));
                wall = if into.abs() > wall.abs() { into } else { wall };
                height = row.last().map_or(lowest, |s: &Stretch| s.height).min(lowest);
            } else {
                rock |= rigid;
            }
            // Most soil stands no face over the floor, and has no lip.
            let climbs = !rigid && solid <= lowest + CLIMBS * wheel.free && stands > floor + rise + FACE;
            let firm =
                climbs.then(|| presses.lip(ground, &ground.spot(cell), floor + rise)).flatten().map(|h| h - rise);
            row.push(Stretch { from, to, height, firm });
        }
        lip |= lipped(&mut row);
        rows.push(row);
    }
    let heights = || rows.iter().flatten().map(|s| s.height);
    let (low, high) = (heights().fold(f64::INFINITY, f64::min), heights().fold(f64::NEG_INFINITY, f64::max));
    if !(rock || lip) || high - low <= EVEN {
        return Felt { road: None, wall, rock, side, split };
    }
    let (mut push, mut climb, mut count) = (0.0, 0.0, 0.0);
    for (height, slope) in rows.iter().filter_map(|row| cams.row(&profile(row))) {
        let pressed = (height - lowest).max(0.0);
        (push, climb, count) = (push + pressed, climb + pressed * slope, count + 1.0);
    }
    // A lip it does not reach yet changes nothing.
    if !rock && (push <= 0.0 || lowest + push / count <= floor + EVEN) {
        return Felt { road: None, wall, rock, side, split };
    }
    let road = if push > 0.0 { (lowest + push / count, climb / push) } else { (lowest - wheel.free, 0.0) };
    Felt { road: Some(road), wall, rock, side, split }
}

/// Stands the packed soil of a lane as high as it lies where it has a face to the ground beside it, and says whether it has.
fn lipped(row: &mut [Stretch]) -> bool {
    let stood = |s: &Stretch| s.firm.unwrap_or(s.height).max(s.height);
    let heights: Vec<f64> = row.iter().map(stood).collect();
    let over = |s: &Stretch| s.firm.is_some_and(|h| h > s.height + FACE);
    let lip =
        (0..heights.len()).any(|i| face(&heights, i) && row.get(i..i + 2).is_some_and(|two| two.iter().any(over)));
    if lip {
        row.iter_mut().zip(heights).for_each(|(s, height)| s.height = height);
    }
    lip
}

/// Whether the ground drops by a face from the `i`th of `heights` to the next: by a good deal more than beside it.
fn face(heights: &[f64], i: usize) -> bool {
    let drop = |i: usize| match heights.get(i..i + 2) {
        Some([a, b]) => (b - a).abs(),
        _ => 0.0,
    };
    let beside = drop(i + 1).max(if i > 0 { drop(i - 1) } else { 0.0 });
    drop(i) > FACE + STEEPER * beside
}

/// A stretch of a line over the ground: the cell it lies on, and where along it the line comes in and goes out.
type Piece = (CellPos, f64, f64);

/// How high each cell stands, m, and whether it is hard, each looked up once: found again by its place in its block of 16 by 16,
/// where the last one seen there is noted, one more than its place in the list.
struct Looks<'a> {
    walk: Walk<'a>,
    known: Vec<(CellPos, f64, bool)>,
    noted: [u8; 256],
}

impl<'a> Looks<'a> {
    fn new(ground: &'a Ground) -> Self {
        Self { walk: ground.walk(), known: Vec::with_capacity(4 * LINE), noted: [0; 256] }
    }

    fn at(&mut self, cell: CellPos) -> (f64, bool) {
        let slot = self.noted.get_mut(cell.in_block());
        let seen = slot.as_ref().and_then(|n| self.known.get(usize::from(**n).checked_sub(1)?));
        if let Some(&(_, stands, hard)) = seen.filter(|k| k.0 == cell) {
            return (stands, hard);
        }
        let spot = self.walk.spot(cell);
        let (stands, hard) = (bank(&spot), is_rock(&spot));
        self.known.push((cell, stands, hard));
        if let Some(n) = slot {
            *n = u8::try_from(self.known.len()).unwrap_or(0);
        }
        (stands, hard)
    }
}

/// How high hard ground stands under `wheel`'s middle, `lane` to its right, over the field's slopes, m; nothing where it is
/// soil.
fn rock(look: &mut Looks<'_>, wheel: &Wheel, lane: f64, across: f64) -> Option<f64> {
    let at = wheel.centre + wheel.right * lane;
    let (stands, hard) = look.at(CellPos::under(Meters::new(at.x), Meters::new(at.z)));
    hard.then_some(stands - across * lane)
}

/// Whether the hard ground under `wheel`'s middle lies lower than it was laid: something has broken it out.
fn broken(ground: &Ground, wheel: &Wheel) -> bool {
    let cell = CellPos::under(Meters::new(wheel.centre.x), Meters::new(wheel.centre.z));
    let spot = ground.spot(cell);
    let [solid, original] = spot.heights();
    is_rock(&spot) && i32::try_from(original - solid).map_or(0.0, f64::from) * UNIT.value() > FACE
}

/// Whether the ground `lane` to the right of `wheel`'s middle is hard and too high for the wheel to have rolled onto it.
fn steep(look: &mut Looks<'_>, wheel: &Wheel, lane: f64, [_, across]: [f64; 2]) -> bool {
    let lowest = wheel.centre.y - wheel.free;
    rock(look, wheel, lane, across).is_some_and(|h| h > lowest + wheel.travel)
}

/// How far the side of a kerb is into `wheel`'s tyre, positive on its right, and how high it bears on it: the nearest steep
/// ground to either side of its middle, where its middle itself is on lower ground. `line` is room for the cells across it.
fn beside(look: &mut Looks<'_>, wheel: &Wheel, slopes: [f64; 2], line: &mut Vec<Piece>) -> (f64, f64) {
    if steep(look, wheel, 0.0, slopes) {
        return (0.0, 0.0);
    }
    let lowest = wheel.centre.y - wheel.free;
    let reach = 0.5 * wheel.width;
    let across = Wheel { forward: wheel.right, ..*wheel };
    let mut most = (0.0_f64, 0.0);
    crossed_cells(&across, 0.0, reach, line);
    for &(cell, from, to) in &*line {
        let mid = 0.5 * (from + to);
        if !steep(look, wheel, mid, slopes) {
            continue;
        }
        let into = if from > 0.0 { reach - from } else { -(reach + to) };
        if into.abs() > most.0.abs() {
            most = (into, 0.5 * (lowest + look.at(cell).0.min(wheel.centre.y)));
        }
    }
    most
}

/// The cells the line `lane` to the right of `wheel` crosses within `reach` of it, each with where along it the line comes in
/// and goes out, put at the end of `out`.
fn crossed_cells(wheel: &Wheel, lane: f64, reach: f64, out: &mut Vec<Piece>) {
    let start = wheel.centre + wheel.right * lane;
    let border = |at: f64, along: f64, s: f64| {
        // Where the line next leaves the row of cells it is in at `s`.
        if along == 0.0 {
            return f64::INFINITY;
        }
        let cells = (at + along * s) / CELL.value();
        let next = if along > 0.0 { floor(cells + 1e-9) + 1.0 } else { -floor(1e-9 - cells) - 1.0 };
        (next * CELL.value() - at) / along
    };
    let mut s = -reach;
    while s < reach {
        let to = border(start.x, wheel.forward.x, s).min(border(start.z, wheel.forward.z, s)).min(reach);
        if to.is_nan() || to <= s {
            break;
        }
        let at = start + wheel.forward * (0.5 * (s + to));
        out.push((CellPos::under(Meters::new(at.x), Meters::new(at.z)), s, to));
        s = to;
    }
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
    let heights: Vec<f64> = row.iter().map(|s| s.height).collect();
    let mut out = Vec::with_capacity(3 * row.len() + 2);
    out.extend(row.first().map(|s| (s.from, s.height)));
    for (i, s) in row.iter().enumerate() {
        out.push((0.5 * (s.from + s.to), s.height));
        let Some(next) = row.get(i + 1) else { continue };
        if face(&heights, i) {
            out.extend([(s.to, s.height), (s.to, next.height)]);
        }
    }
    out.extend(row.last().map(|s| (s.to, s.height)));
    out
}

#[cfg(test)]
mod tests;
