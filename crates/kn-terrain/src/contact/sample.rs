//! What the ground under a patch is (`terrain.md` §5.1): its heights at the patch's own sample points, the plane
//! through them, the steps ahead and beside it, and the soil's laws there, with its memory of earlier passes.

use kn_math::DVec3;
use kn_terrain_contact::{
    BearingLocal, BekkerLocal, MAX_SAMPLES, PatchQuery, PatchSample, ShearLocal, SurfaceClass, SurfaceTexture,
    slip_sinkage_k,
};
use kn_terrain_soil::{
    Footing, Founded, MAT_DEPTH, SoilKind, SoilParams, TORN_MAT, buoyant_density, footing_strength, packed_strength,
};
use kn_terrain_world::{CELL, CellPos, FinePatch, GRAVITY, Layer, PatchKey, Spot, UNIT, World};
use kn_units::{Kelvin, Meters, MetersPerSecond, Pascals, PascalsPerMeter};

use super::dug::holds;
use super::law::{laid_law, unfrozen};

/// The surface's temperature until the weather carries one: the ISA's sea-level 15 °C (ISO 2533:1975).
pub const SURFACE_TEMPERATURE: Kelvin = match Kelvin::new(288.15) {
    Some(t) => t,
    None => Kelvin::STANDARD_AMBIENT,
};

/// The ground's answer to `q`.
#[must_use]
pub fn sample(world: &World, q: &PatchQuery) -> PatchSample {
    let centre = DVec3::new(q.centre[0].value(), q.centre[1].value(), q.centre[2].value());
    let forward = level(q.forward);
    let right = level(q.right);
    let at = |p: DVec3| CellPos::under(Meters::new(p.x), Meters::new(p.z));
    let mut heights = [Meters::new(0.0); MAX_SAMPLES];
    let mut loose = [Meters::new(0.0); MAX_SAMPLES];
    let mut points: Vec<(f64, f64, f64)> = Vec::with_capacity(MAX_SAMPLES);
    let mut pressed = 0.0;
    let count = usize::from(q.sample_count).min(MAX_SAMPLES);
    let mut read = reader(world);
    for ((&(f, r), h), l) in q.sample_offsets.iter().take(count).zip(&mut heights).zip(&mut loose) {
        let cell = at(centre + forward * f.value() + right * r.value());
        let [surface, over, memory] = read(cell);
        *h = Meters::new(surface);
        *l = Meters::new(over.max(0.0));
        points.push((f.value(), r.value(), surface));
        pressed += memory;
    }
    let middle = at(centre);
    let spot = world.spot(middle);
    if points.is_empty() {
        let s = world.surface(middle);
        points.push((0.0, 0.0, s));
        pressed = world.preconsolidation(middle).value();
    }
    let n = f64::from(u32::try_from(points.len()).unwrap_or(1));
    let floor = points.iter().map(|p| p.2).sum::<f64>() / n;
    let (b, c) = slopes(&points);
    let normal = (DVec3::Y - forward * b - right * c).normalize_or(DVec3::Y);
    let mut edge = |p: DVec3| Meters::new(read(at(p))[0] - floor);
    let half = 0.5 * CELL.value();
    let kind = kind_under(&spot, world.loose_ticks(middle));
    let patch = world.patch(PatchKey::of(middle));
    let preconsolidation = Pascals::new(pressed / n);
    let width = q.width.min(q.length);
    // What shears and gives way under a footing reaches about its width down.
    let state = spot.condition();
    let soil = packed(world, &spot, kind, state.soil(kind, width));
    let (cohesion, friction) = (soil.cohesion, soil.friction);
    let laid = spot.fill().last().filter(|l| l.kind == kind).map(Layer::density);
    let law = laid_law(&state, (kind, state.hard()), laid);
    // The memory is the unfrozen ground's: under frost the same depth stands for more.
    let deepest = laid_law(&unfrozen(&spot), (kind, false), laid).sinkage(width, preconsolidation);
    let preconsolidation = if state.hard() { law.pressure(width, deepest) } else { preconsolidation };
    let (held, slides) = laid
        .filter(|_| !state.hard())
        .map_or((cohesion, friction), |density| footing_strength(kind, density, (cohesion, friction)));
    // Under open water it bears by what is left of its weight.
    let flood = world.flooded(middle);
    let density = if flood > 0.0 { buoyant_density(kind) } else { soil.bank_density };
    let unit_weight = PascalsPerMeter::new(density.value() * GRAVITY);
    let footing = Footing::new(q.width, q.length);
    let on = Founded::new(&footing, held, slides, unit_weight);
    let clearance = soil_units(&spot);
    let water = patch.and_then(|p| p.puddle_nm(middle)).map_or(0.0, |nm| f64::from(nm) * 1e-9);
    let cover = world.snow(middle);
    let snow = cover.depth().value();
    let class = if clearance <= 0 {
        SurfaceClass::Rigid
    } else if snow > 0.0 {
        SurfaceClass::SnowOverSoil
    } else {
        SurfaceClass::Deformable
    };
    let (left, right_wall) =
        (edge(centre - right * (0.5 * q.width.value() + half)), edge(centre + right * (0.5 * q.width.value() + half)));
    let (road_water, ice, surface_temp) = weather_film(patch, class);
    PatchSample {
        surface_height: Meters::new(floor),
        surface_normal: normal.to_array(),
        point_heights: heights,
        point_loose: loose,
        ahead_step: edge(centre + forward * (0.5 * q.length.value() + half)),
        side_rut_left: left,
        side_rut_right: right_wall,
        bedrock_clearance: Meters::new(units_m(clearance.max(0))),
        water_depth: Meters::new(water + road_water + flood),
        snow_depth: Meters::new(snow),
        snow_glaze: cover.polished(),
        surface_temp,
        deck_velocity: [MetersPerSecond::new(0.0); 3],
        surface_class: class,
        texture: SurfaceTexture::default(),
        ice_film: Meters::new(ice),
        bekker: BekkerLocal { law, reload: soil.reload, deepest, preconsolidation },
        shear: ShearLocal {
            cohesion,
            friction,
            modulus: soil.shear_modulus,
            residual: soil.residual_ratio,
            adhesion: soil.adhesion,
        },
        bearing: BearingLocal {
            ultimate: on.capacity(Meters::new(0.0)),
            embedded: on.capacity(embedment(&footing, left, right_wall)),
            cohesion: held,
            friction: slides,
            unit_weight,
            elastic: soil.elastic,
        },
        slip_sinkage_k: slip_sinkage_k(kind).unwrap_or(0.0),
    }
}

/// Reads cells of the ground for [`sample`]: how high each stands with its loose soil, how much of that is loose, m, and the pressure its bank
/// remembers, Pa. Several of a small patch's points lie in one cell, which is looked up once.
fn reader(world: &World) -> impl FnMut(CellPos) -> [f64; 3] + '_ {
    let mut read: Vec<(CellPos, [f64; 3])> = Vec::with_capacity(MAX_SAMPLES);
    let mut walk = world.walk();
    move |cell| {
        if let Some(&(_, known)) = read.iter().rev().find(|(c, _)| *c == cell) {
            return known;
        }
        let spot = walk.spot(cell);
        let surface = walk.surface(cell);
        let all = [surface, surface - units_m(spot.solid_units()), spot.preconsolidation().value()];
        read.push((cell, all));
        all
    }
}

/// How much soil lies between the bank's top at `spot` and the bedrock, in 40 µm units: nothing, or less, on rock and paving.
fn soil_units(spot: &Spot<'_>) -> i64 {
    let [solid, original] = spot.heights();
    let cut = (original - solid).max(0);
    spot.strata().map_or(0, |s| s.soil_depth() - cut).max(spot.fill_units())
}

/// How much soil lies between the bank's top at `cell` and the bedrock: none on rock and paving, which hold a contact without
/// giving way.
#[must_use]
pub fn soil_left(world: &World, cell: CellPos) -> Meters {
    Meters::new(units_m(soil_units(&world.spot(cell)).max(0)))
}

/// Whether the ground at `spot` is rock or paving: no [`soil_left`].
#[must_use]
pub fn is_rock(spot: &Spot<'_>) -> bool {
    soil_units(spot) <= 0
}

/// The weather's film on the patch (`kn-couple-weather`): its water and ice, m, lie on hard ground only; its
/// temperature on all ground, the standard surface temperature where the weather has written none.
fn weather_film(patch: Option<&FinePatch>, class: SurfaceClass) -> (f64, f64, Kelvin) {
    let road = patch.map(FinePatch::road).unwrap_or_default();
    let hard = class == SurfaceClass::Rigid;
    let film = |nm: u32| if hard { f64::from(nm) * 1e-9 } else { 0.0 };
    let temperature = Kelvin::new(f64::from(road.temperature_ck) / 100.0)
        .filter(|_| road.temperature_ck > 0)
        .unwrap_or(SURFACE_TEMPERATURE);
    (film(road.water_nm), film(road.ice_nm), temperature)
}

/// How deep a footing stands under the ground beside it, the walls of its rut `left` and `right` over its floor: the
/// lower wall, as the soil fails out on its weaker side, and none where that wall stands under the floor, as on a
/// hillside. The soil beside the footing is a surcharge `q = γ D` that its failure wedges must lift, so the bearing
/// capacity grows with it by `γ D N_q s_q` (Terzaghi, *Theoretical Soil Mechanics*, 1943; Vesić 1973; Das, *Principles
/// of Foundation Engineering*, 7th ed., 2010, ch. 3): read at depth 0, a track's station that sank in its own rut never
/// carried more, and a crawler turning on its spot sank on and on (decisions §372). Terzaghi's theory is that of a
/// shallow footing, `D` no more than its width `B` (Das 2010, §3.2), so the depth is held to that.
fn embedment(footing: &Footing, left: Meters, right: Meters) -> Meters {
    Meters::new(left.value().min(right.value()).clamp(0.0, footing.width.value()))
}

/// `soil`, `kind` as the weather has left it at `spot` where a contact meets it, with what it is packed to: it holds together with more than its bank's
/// where it is fill rolled denser than that ([`packed_strength`]), and on peat pressed or cut through its root mat only with what the bog
/// under it does: the roots were its cohesion ([`TORN_MAT`]).
fn packed(world: &World, spot: &Spot<'_>, kind: SoilKind, soil: SoilParams) -> SoilParams {
    let own = kind.params();
    if kind == SoilKind::Peat && units_m(spot.original_units() - spot.solid_units()) > MAT_DEPTH.value() {
        let roots = (1.0 - TORN_MAT) * own.cohesion.value();
        return SoilParams { cohesion: Pascals::new((soil.cohesion.value() - roots).max(0.0)), ..soil };
    }
    let Some(top) = spot.fill().last().filter(|l| l.kind == kind) else { return soil };
    holds(world, spot.cell(), (kind, soil), packed_strength(kind, top.density()))
}

/// The soil a contact meets at `spot`: the kind of the `loose` soil on it that it holds most of, or the bank's kind at its surface.
fn kind_under(spot: &Spot<'_>, loose: [u32; 8]) -> SoilKind {
    if let Some((kind, _)) = SoilKind::ALL.into_iter().zip(loose).filter(|&(_, n)| n > 0).max_by_key(|&(_, n)| n) {
        return kind;
    }
    spot.kind_at(spot.solid_units())
        .or_else(|| spot.strata().and_then(|s| s.layers().last().map(|l| l.0)))
        .unwrap_or(SoilKind::Loam)
}

/// The least-squares plane `h = a + b f + c r` through the points' heights: its slopes `b`, `c` along the patch's
/// two axes (none where the points do not span a plane). A slope is fitted only along an axis the points spread
/// along by a quarter of a cell or more, root mean square, as two rows of cells do: points in one row of cells show
/// the ground's slope across them and none along, which they cannot resolve. Fitted along a spread of a millimetre,
/// a few centimetres between the cells across read as a wall.
pub(super) fn slopes(points: &[(f64, f64, f64)]) -> (f64, f64) {
    let n = f64::from(u32::try_from(points.len()).unwrap_or(0));
    if n < 3.0 {
        return (0.0, 0.0);
    }
    let mean = |g: &dyn Fn(&(f64, f64, f64)) -> f64| points.iter().map(g).sum::<f64>() / n;
    let (mf, mr, mh) = (mean(&|p| p.0), mean(&|p| p.1), mean(&|p| p.2));
    let (mut ff, mut rr, mut fr, mut fh, mut rh) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for &(f, r, h) in points {
        let (f, r, h) = (f - mf, r - mr, h - mh);
        ff += f * f;
        rr += r * r;
        fr += f * r;
        fh += f * h;
        rh += r * h;
    }
    let least = n * (0.25 * CELL.value()) * (0.25 * CELL.value());
    match (ff >= least, rr >= least) {
        (true, true) => {
            let det = ff * rr - fr * fr;
            if det.abs() < 1e-12 {
                return (0.0, 0.0);
            }
            ((fh * rr - rh * fr) / det, (rh * ff - fh * fr) / det)
        }
        (true, false) => (fh / ff, 0.0),
        (false, true) => (0.0, rh / rr),
        (false, false) => (0.0, 0.0),
    }
}

/// A direction along the ground, level and of unit length.
pub(super) fn level(v: [f64; 3]) -> DVec3 {
    DVec3::new(v[0], 0.0, v[2]).normalize_or_zero()
}

/// Whole 40 µm units as metres.
pub(super) fn units_m(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from) * UNIT.value()
}
