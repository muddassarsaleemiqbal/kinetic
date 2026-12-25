//! What the ground remembers under a rolling contact: how deep each cell's bank was pressed, the virgin datum of the
//! ground a contact rolls onto, and the compaction resistance of pressing it deeper (`docs/decisions.md` §142, §144,
//! §348). Shared by every contact that rolls on soil: a rigid wheel or a track's shoe (`kn-couple-terrain`) and a
//! pneumatic tyre (`kn-couple-traction`).

use kn_math::DVec3;
use kn_terrain_contact::{MAX_SAMPLES, PatchQuery, PatchSample};
use kn_terrain_world::{CELL, CellPos, Spot, UNIT, World};
use kn_units::{Meters, Newtons, Pascals};

use super::law::{Crossed, crossed, crossed_in, kept, unfrozen, yields_to};
use super::rut::{f64_of, floor_units, plane_height, rise, rut_height};
use super::sample::slopes;
use crate::Edit;

/// The depth `cell`'s bank was pressed by, straight down: Bekker's sinkage, at `width`, under the pressure it remembers, through the
/// law of its bank soil ([`super::bank_law`]), square to the ground ([`super::lean`]). Frost in it changes nothing.
///
/// Where the bank stands in a layer under the top one, and stood over that layer when it was last cut or laid
/// ([`World::dug_units`]), the contact pressed down through the layers over it, and the depth is the whole way from there;
/// where it was dug down into the layer first, it is the sinkage in that layer alone.
///
/// None where the bank stands on its bedrock: rock and paving do not sink, whatever pressure a tyre that overlapped
/// their edge left on them. Read through loam's law, asphalt that remembered 320 kPa stood 10 cm under its datum, and
/// each tyre leaving a gravel road for it dug the gravel at its edge deeper.
#[must_use]
pub fn pressed_depth(world: &World, cell: CellPos, width: Meters) -> Meters {
    pressed_at(&world.spot(cell), width)
}

/// [`pressed_depth`] at `spot`.
#[must_use]
pub fn pressed_at(spot: &Spot<'_>, width: Meters) -> Meters {
    let pressure = spot.preconsolidation();
    if pressure.value() <= 0.0 {
        return Meters::new(0.0);
    }
    let [solid, original] = spot.heights();
    if spot.strata().is_some_and(|s| original - solid >= s.soil_depth()) {
        return Meters::new(0.0);
    }
    let solid = units_m(solid);
    let from = units_m(original).max(solid);
    let Some(bank) = crossed_in(spot, unfrozen(spot), from, solid).last() else {
        return Meters::new(0.0);
    };
    let z = bank.sinkage(width, pressure);
    let dug = units_m(spot.dug_units());
    if bank.top <= dug {
        return z;
    }
    // Soil laid as fill keeps no height it was laid at: there, a sinkage that reaches up through all it lost of its layer,
    // within a hundredth past the memory's rounding, came from over it.
    let through = spot.fill().is_empty() || z.value() >= 0.99 * (bank.bottom - bank.top) - UNIT.value();
    if through { Meters::new(bank.bottom - dug) } else { z }
}

/// One point of the ground a contact rolls onto ([`ground_ahead`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ahead {
    /// The cell under it.
    pub cell: CellPos,
    /// Its virgin datum.
    pub datum: Meters,
    /// How deep under that the ground has yielded there already, at the contact's width ([`pressed_depth`]).
    pub yielded: Meters,
}

/// The ground a rolling contact rolls onto: the cells at four points across the contact's `width` at `ahead`, and each
/// point's virgin datum, the bank's height plus the depth Bekker's virgin curve reaches at the pressure that cell
/// remembers, through the law of the soil that carried it ([`pressed_depth`]). Bekker's sinkage `z` and compaction
/// resistance are measured from this ground, the surface the contact's front first meets (Bekker 1956; Wong, *Theory of
/// Ground Vehicles*, 4th ed., 2008, §4.1, fig. 4.1); the contact's own rut lies behind it.
#[must_use]
pub fn ground_ahead(world: &World, (ahead, right): (DVec3, DVec3), width: Meters) -> [Ahead; 4] {
    // Two points of a narrow contact often lie in one cell.
    let (mut last, mut walk) = (None::<Ahead>, world.walk());
    [-0.375, -0.125, 0.125, 0.375].map(|r| {
        let p = ahead + right * (r * width.value());
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        if let Some(same) = last.filter(|l| l.cell == cell) {
            return same;
        }
        let spot = walk.spot(cell);
        let yielded = pressed_at(&spot, width);
        let datum = Meters::new(units_m(spot.solid_units()) + yielded.value());
        *last.insert(Ahead { cell, datum, yielded })
    })
}

/// The compaction resistance of the ground ahead, its points' datums `ahead` ([`ground_ahead`]): the mean over them of
/// `b k (z^(n+1) − s^(n+1)) / (n + 1)` (Bekker 1956; Wong 2008, eq. 2.49), a force along the ground, summed over the layers of that point's own
/// bank the contact presses it down through ([`crossed`]), to its bottom over that point's cell, `low` of the cell and
/// its datum: on a hillside a flat contact's bottom climbs with the ground across it. `z` is the depth it presses of the
/// layer and `s` the depth of it that point's ground has already yielded ([`pressed_depth`]). With rigid unloading (decisions
/// §778), the ground above `s` reloads without work and only what passes it yields along the virgin curve, so a
/// contact in its leader's rut pays for nothing it does not press deeper. Soil that springs back is
/// [`super::compaction_springing`]'s. Depths are counted square to the ground ([`super::lean`]).
#[must_use]
pub fn compaction_ahead(
    world: &World,
    ahead: &[Ahead; 4],
    width: Meters,
    low: impl Fn(CellPos, Meters) -> Meters,
) -> Newtons {
    let mut last: Option<(Ahead, f64)> = None;
    let sum: f64 = ahead
        .iter()
        .map(|&point| {
            if let Some((_, work)) = last.filter(|l| l.0 == point) {
                return work;
            }
            let Ahead { cell, datum, yielded } = point;
            let floor = low(cell, datum);
            // Pressed no deeper than it has yielded already, as in its leader's rut, no layer of it takes any work.
            let work = if datum.value() - floor.value() <= yielded.value().max(0.0) {
                0.0
            } else {
                crossed(world, cell, datum.value(), floor.value())
                    .map(|c| work_between(&c, width, yielded.value()))
                    .sum::<f64>()
            };
            last.insert((point, work)).1
        })
        .sum();
    Newtons::new(width.value() * sum / 4.0)
}

/// The work an area of the ground takes to press the layer `c` a contact of `width` has come down through from where it stood when
/// the contact was `from` deep, J/m²: `k (z^(n+1) − s^(n+1)) / (n + 1)`, `z` what it has pressed of the layer now and
/// `s` then, square to the ground.
pub(super) fn work_between(c: &Crossed, width: Meters, from: f64) -> f64 {
    let z = c.pressed().value();
    let s = ((from - c.top) * c.lean).clamp(0.0, z);
    // In its leader's rut most of it has yielded further already.
    if s >= z {
        return 0.0;
    }
    let (k, n1) = (c.law.modulus(width), c.law.n + 1.0);
    k * (libm::pow(z, n1) - libm::pow(s, n1)) / n1
}

/// The virgin ground under a patch, its ruts taken out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Virgin {
    /// The virgin datum's height under the patch's centre.
    pub datum: Meters,
    /// The virgin datum's normal, a unit vector, world: the ground's own slope, which its ruts and berms do not tilt.
    pub normal: [f64; 3],
    /// The floor the patch stands on: the virgin datum under its centre, lowered by the most the ground under the
    /// patch stands below it.
    pub floor: Meters,
}

/// One sample point of the ground under a patch ([`ground_points`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundPoint {
    /// The centre of the cell the point was read from, level, from the patch's centre, world.
    pub at: DVec3,
    /// The ground's height there, its loose soil on it.
    pub surface: Meters,
    /// The virgin datum's height there: the bank's height (the surface less its loose soil) plus the depth Bekker's
    /// virgin curve reaches at the contact's width under the pressure that cell remembers ([`pressed_depth`]).
    pub datum: Meters,
    /// Where the bank lay there before it was pressed: up by the depth its memory holds, but no higher than it stood
    /// before any wheel, as laid or as a tool left it ([`World::dug_units`], [`World::laid_units`]). A roller that left a road's surface level leaves its datum over it, the pressure's
    /// depth on the virgin curve, and no slope up to it: a contact that took that step for a slope dug itself in at a
    /// rolled road's edge (`docs/decisions.md` §661).
    pub lay: Meters,
    /// The cell the point was read from.
    pub cell: CellPos,
}

/// Where the bank at `spot` stood before any wheel, m: its own soil as laid or as a tool left it, and its fill as thick as it was laid.
fn first(spot: &Spot<'_>) -> f64 {
    units_m(spot.original_units() - spot.dug_units() + spot.laid_units())
}

/// The ground under the patch `q` that `found` answered, at each of its sample points, each placed at the centre of
/// the cell it was read from: a cell's height is its centre's. Placed at the sample point instead, a hillside read as
/// its cells' steps, every cell a sample point's offset from its centre too high or too low, and the patch's floor a
/// step under the hill (decisions §358).
#[must_use]
pub fn ground_points(world: &World, q: &PatchQuery, found: &PatchSample, width: Meters) -> Vec<GroundPoint> {
    let centre = DVec3::new(q.centre[0].value(), 0.0, q.centre[2].value());
    let level = |v: [f64; 3]| DVec3::new(v[0], 0.0, v[2]).normalize_or_zero();
    let (forward, right) = (level(q.forward), level(q.right));
    let count = usize::from(q.sample_count).min(MAX_SAMPLES);
    let mut walk = world.walk();
    let mut out: Vec<GroundPoint> = Vec::with_capacity(count);
    for (&(f, r), (h, l)) in q.sample_offsets.iter().zip(found.point_heights.iter().zip(&found.point_loose)).take(count)
    {
        let p = centre + forward * f.value() + right * r.value();
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        // A tyre's sixteen points lie in some five cells, and all of one cell are the same.
        if let Some(&same) = out.iter().rev().find(|g| g.cell == cell) {
            out.push(same);
            continue;
        }
        let bank = h.value() - l.value();
        let spot = walk.spot(cell);
        let datum = bank + pressed_at(&spot, width).value();
        let lay = Meters::new(datum.min(first(&spot).max(bank)));
        out.push(GroundPoint { at: cell_middle(cell) - centre, surface: *h, datum: Meters::new(datum), lay, cell });
    }
    out
}

/// The virgin ground under the patch `q` that `found` answered: the plane at its points' mean virgin datum that slopes as
/// the ground lay before it was pressed, in least squares ([`ground_points`]). Where a rut has been pressed it is the ground as it stood before (Bekker 1969; Holm
/// 1969), so a contact half on its own rut and half on fresh ground reads the ground's own slope, not a step up the
/// length of its patch, and measures its sinkage from the ground it pressed.
#[must_use]
pub fn virgin(world: &World, q: &PatchQuery, found: &PatchSample, width: Meters) -> Virgin {
    virgin_of(&ground_points(world, q, found, width), q, found)
}

/// [`virgin`] through the points `read` under the patch, where they are to hand.
#[must_use]
pub fn virgin_of(read: &[GroundPoint], q: &PatchQuery, found: &PatchSample) -> Virgin {
    let level = |v: [f64; 3]| DVec3::new(v[0], 0.0, v[2]).normalize_or_zero();
    let (forward, right) = (level(q.forward), level(q.right));
    let points: Vec<(f64, f64, f64, f64)> =
        read.iter().map(|g| (g.at.dot(forward), g.at.dot(right), g.datum.value(), g.surface.value())).collect();
    let n = f64::from(u32::try_from(points.len()).unwrap_or(0));
    if n < 1.0 {
        let h = found.surface_height;
        return Virgin { datum: h, normal: found.surface_normal, floor: h };
    }
    let fitted: Vec<(f64, f64, f64)> = points.iter().map(|&(f, r, d, _)| (f, r, d)).collect();
    let lay: Vec<_> = points.iter().zip(read).map(|(&(f, r, ..), g)| (f, r, g.lay.value())).collect();
    let (b, c) = slopes(&lay);
    let sum = fitted.iter().fold((0.0, 0.0, 0.0), |s, p| (s.0 + p.0, s.1 + p.1, s.2 + p.2));
    let (mf, mr, md) = (sum.0 / n, sum.1 / n, sum.2 / n);
    let plane = |f: f64, r: f64| md + b * (f - mf) + c * (r - mr);
    let datum = plane(0.0, 0.0);
    let below = points.iter().map(|&(f, r, _, h)| h - plane(f, r)).fold(f64::INFINITY, f64::min);
    let normal = (DVec3::Y - forward * b - right * c).normalize_or(DVec3::Y);
    Virgin { datum: Meters::new(datum), normal: normal.to_array(), floor: Meters::new(datum + below) }
}

/// The most the ground of any cell `found` read under the patch `q` stands over the plane through the patch's centre
/// at `floor` whose unit normal is `normal`, each cell's height at its centre: what a flat contact lying on that plane
/// would press ([`super::rut::plane_rut_edits`]). Nothing stands over it where this is under a unit.
#[must_use]
pub fn standing(q: &PatchQuery, found: &PatchSample, floor: Meters, normal: [f64; 3]) -> Meters {
    let centre = DVec3::new(q.centre[0].value(), 0.0, q.centre[2].value());
    let level = |v: [f64; 3]| DVec3::new(v[0], 0.0, v[2]).normalize_or_zero();
    let (forward, right) = (level(q.forward), level(q.right));
    let n = DVec3::from_array(normal);
    let count = usize::from(q.sample_count).min(MAX_SAMPLES);
    let most =
        q.sample_offsets.iter().zip(&found.point_heights).take(count).fold(f64::NEG_INFINITY, |most, (&(f, r), h)| {
            let p = centre + forward * f.value() + right * r.value();
            let at = cell_middle(CellPos::under(Meters::new(p.x), Meters::new(p.z))) - centre;
            most.max(h.value() - floor.value() - rise(n, at))
        });
    Meters::new(most)
}

/// A cell's centre, level at height 0.
#[must_use]
pub fn cell_middle(cell: CellPos) -> DVec3 {
    DVec3::new((f64_of(cell.x) + 0.5) * CELL.value(), 0.0, (f64_of(cell.z) + 0.5) * CELL.value())
}

/// `edits` of a rut pressed from the virgin datum `datum`, each cell's press remembering the pressure the soil carried
/// where it yielded to: Bekker's virgin pressure at `width` at the depth of the cell's own floor under the datum, read
/// through the law of the soil left at that floor ([`super::virgin_pressure`], the law it is read back through), no more than the
/// soil's bearing capacity `most` (Bekker 1969; Wong 2008, §2.2; Holm 1969, multi-pass). The soil carried that pressure
/// where the contact stopped, not the step's mean force, which met the soil at the step's start and would leave the
/// memory a step's travel behind the rut. Other edits pass through. A level datum: [`remembered_on`] for a sloped one.
#[must_use]
pub fn remembered(world: &World, edits: Vec<Edit>, datum: Meters, width: Meters, most: Pascals) -> Vec<Edit> {
    remembered_on(world, edits, (DVec3::new(0.0, datum.value(), 0.0), [0.0, 1.0, 0.0]), width, most)
}

/// [`remembered`] under a virgin datum that is the plane through `datum`'s point whose unit normal is its second: each
/// cell's depth measured from the datum over the cell's own centre. Measured from the datum's height at the patch's
/// centre, a hillside's lower cells remembered the pressure of a rut a cell's fall deeper than they were pressed, and
/// the next pass read the ground as already sunk that far (decisions §358).
#[must_use]
pub fn remembered_on(
    world: &World,
    edits: Vec<Edit>,
    datum: (DVec3, [f64; 3]),
    width: Meters,
    most: Pascals,
) -> Vec<Edit> {
    edits
        .into_iter()
        .map(|edit| match edit {
            Edit::Press { cell, floor, berms, right, .. } => {
                let over = plane_height(datum, cell_middle(cell)).value();
                let pressure = kept(world, cell, (over, rut_height(floor).value()), (width, most));
                Edit::Press { cell, floor, pressure, berms, right }
            }
            other => other,
        })
        .collect()
}

/// [`remembered`] with each cell's depth measured from its own virgin datum as it stood before the press: its bank's
/// height plus the depth Bekker's virgin curve reaches at `width` under the pressure the cell already remembers
/// ([`pressed_depth`]), as [`ground_ahead`] reads the ground a contact rolls onto (Bekker 1969; Holm 1969). A plane
/// datum fitted through the patch read a pit's edge as a steep hill: a flat face pressing the ground beside the pit
/// remembered the pressure of a rut its fall down that hill deep, and the next step read that ground as sunk that far
/// (decisions §374).
#[must_use]
pub fn remembered_each(world: &World, edits: Vec<Edit>, width: Meters, most: Pascals) -> Vec<Edit> {
    edits
        .into_iter()
        .map(|edit| match edit {
            Edit::Press { cell, floor, berms, right, .. } => {
                let datum = units_m(world.solid_units(cell)) + pressed_depth(world, cell, width).value();
                let pressure = kept(world, cell, (datum, rut_height(floor).value()), (width, most));
                Edit::Press { cell, floor, pressure, berms, right }
            }
            other => other,
        })
        .collect()
}

/// `edits` with each press no deeper under its cell's own virgin datum (as [`remembered_each`] reads it) than `most`
/// presses it at `width`: Bekker's virgin curve reaches no further under the soil's bearing capacity (Wong 2008, §2.4);
/// what lies past it the soil does not compress but gives way, which a contact that did not carry its ground's whole
/// capacity has not made it do. Pressed past it, a cell's bank fell under its memory's depth and its virgin datum fell
/// with it, so the next step read the contact's own rut as sunk ground (`docs/decisions.md` §435).
#[must_use]
pub fn within_capacity(world: &World, edits: Vec<Edit>, width: Meters, most: Pascals) -> Vec<Edit> {
    edits
        .into_iter()
        .map(|edit| match edit {
            Edit::Press { cell, floor, pressure, berms, right } => {
                let datum = units_m(world.solid_units(cell)) + pressed_depth(world, cell, width).value();
                let deepest = yields_to(world, cell, datum, width, most);
                Edit::Press { cell, floor: floor.max(floor_units(deepest)), pressure, berms, right }
            }
            other => other,
        })
        .collect()
}

/// Whole 40 µm units as metres.
fn units_m(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from) * UNIT.value()
}
