//! What the ground holds a bucket's lip with (`terrain.md` §4.1, §4.2 A), strip by strip along it, a cell to a strip: a lip half out of an
//! uneven bank is held where it digs, and twists its bucket.
//!
//! - **The bank** ahead of the face fails along Reece and McKyes's wedge at the strip's own depth, under what lies loose on it.
//! - **Loose soil** the lip goes into fails the same way, at its own weight and the angle it lies at, holding nothing together. The face
//!   meets no more of it than its own length.
//! - **What the bucket has in it** stands on the wedge of what comes in and has to go up with it: the heaped weight `Q` of the
//!   earthmoving equation. The last of a bucketful is what stalls a machine. (Vortex, a trainers' simulator, is run with a tenth of the
//!   term, Haeri and others 2020, as arXiv:2309.02575 has it, to fit its own soil; the equation's whole one is kept here.)
//! - **Its sides** go through the ground beside it as it digs, and rub along what stands there: by the soil's adhesion all over what is
//!   under, and by its friction where it leans on them, at Rankine's active pressure `K_a γ z − 2 c √K_a`, which a bank that holds
//!   together has none of near its top (Terzaghi, *Theoretical Soil Mechanics*, 1943; a cut's walls have already given a little).
//! - **Pressed down,** the lip's own thickness bears on the bank under it at Terzaghi's capacity at its depth.

use kn_math::DVec3;
use kn_terrain_soil::{Footing, SoilKind, SoilParams, capacity};
use kn_terrain_tool::{Cut, Tool, cut};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians};

use crate::climb::climbs;
use crate::cutter::{f64_of, whole};

/// The most strips a lip is cut up in.
const STRIPS: usize = 24;

/// A lip on its way through the ground.
#[derive(Clone, Copy, Debug)]
pub(super) struct Way {
    /// Its two ends where the step's cut is found, world.
    pub(super) ends: [DVec3; 2],
    /// The level way it advances, and how fast, m/s.
    pub(super) ahead: DVec3,
    pub(super) speed: f64,
    /// Its face's rake, and its length back from the lip, m.
    pub(super) rake: Radians,
    pub(super) face: f64,
    /// The weight of what it carries, N.
    pub(super) carries: f64,
    pub(super) gravity: f64,
}

/// What the ground holds a lip with.
#[derive(Clone, Copy, Debug)]
pub(super) struct Dig {
    pub(super) cut: Cut,
    /// How far along the lip that acts, 0 to 1.
    pub(super) at: f64,
    /// The bank's part of the lip as one cut, its kind and how much of the lip that is; none for a lip in loose soil alone.
    pub(super) bank: Option<(Tool, SoilKind, f64)>,
}

/// One strip: the bank over the lip as it stood before the pass, the loose soil ahead over both, m, and the cells of either.
struct Strip {
    place: f64,
    depth: f64,
    loose: f64,
    at: CellPos,
    ahead: CellPos,
    height: f64,
    /// Its place on the lip, world.
    lip: DVec3,
}

/// The number of strips along a lip `long` metres, and one's place on it, 0 to 1.
fn strips(long: f64) -> impl Iterator<Item = f64> {
    let count = usize::try_from(whole((long / CELL.value()).ceil())).unwrap_or(1).clamp(1, STRIPS);
    let n = f64::from(u32::try_from(count).unwrap_or(1));
    (0..count).map(move |i| (f64::from(u32::try_from(i).unwrap_or(0)) + 0.5) / n)
}

/// The ground along the lip, where any of it is over it; `stood` gives a cell's bank before the pass, m.
fn along(ground: &Ground, way: &Way, stood: impl Fn(CellPos) -> f64) -> Vec<Strip> {
    let [a, b] = way.ends;
    let cell = |p: DVec3| CellPos::under(Meters::new(p.x), Meters::new(p.z));
    let look = |place: f64| {
        let lip = a + (b - a) * place;
        // The loose soil is read a cell ahead: the lip has the rest of its own cell's in it already.
        let (at, ahead) = (cell(lip), cell(lip + way.ahead * CELL.value()));
        let bank = f64_of(ground.solid_units(ahead)) * UNIT.value();
        let loose = bank + ground.loose_deep(ahead).value() - bank.max(lip.y);
        Strip { place, depth: stood(at) - lip.y, loose: loose.clamp(0.0, way.face), at, ahead, height: lip.y, lip }
    };
    strips((b - a).length()).map(look).filter(|s| s.depth > 0.0 || s.loose > 0.0).collect()
}

/// The kind that most of the loose soil on `cell` is.
fn mostly(ground: &Ground, cell: CellPos) -> Option<SoilKind> {
    let lies = ground.loose_ticks(cell);
    SoilKind::ALL.into_iter().max_by_key(|k| lies.get(k.index()).copied().unwrap_or(0))
}

/// What the ground beside the lip's end at `end`, the bank `out` of it, rubs one side of the bucket with, N. Its sides stand on its face:
/// they are `depth` in the ground at the lip and less behind it, as the face rises.
fn flank(ground: &Ground, way: &Way, (end, out): (DVec3, DVec3), stood: &impl Fn(CellPos) -> f64) -> f64 {
    let at = end + out * CELL.value();
    let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
    let depth = stood(cell) - end.y;
    let Some(kind) = ground.kind_at(cell, whole(end.y / UNIT.value())).filter(|_| depth > 0.0) else { return 0.0 };
    let soil = ground.condition(cell).soil(kind, Meters::new(depth));
    let weight = soil.bank_density.value() * way.gravity;
    let (sin, cos) = libm::sincos(way.rake.value());
    let along = if way.face * sin > depth { depth * cos / sin } else { way.face * cos };
    let behind = (depth - way.face * sin).max(0.0);
    let active = libm::pow(libm::tan(0.25 * core::f64::consts::PI - 0.5 * soil.friction.value()), 2.0);
    // The bank stands by itself to `stands` down, and leans on the plate under that: `∫ (h − stands)²/2` along it.
    let stands = 2.0 * soil.cohesion.value() / (weight * libm::sqrt(active)).max(1e-9);
    let [d, b] = [depth, behind].map(|h| (h - stands).max(0.0));
    let leaning = if depth > behind { (d * d * d - b * b * b) / (6.0 * (depth - behind)) } else { 0.5 * d * d };
    along
        * (soil.adhesion.value() * 0.5 * (depth + behind)
            + active * weight * leaning * libm::tan(soil.steel_friction.value()))
}

/// What the ground holds the lip with on its `way`; none where it is out of it, or not advancing.
pub(super) fn dig(ground: &Ground, way: &Way, stood: impl Fn(CellPos) -> f64) -> Option<Dig> {
    let found = along(ground, way, &stood);
    let long = (way.ends[1] - way.ends[0]).length();
    let count = f64::from(u32::try_from(strips(long).count()).unwrap_or(1));
    let (wide, met) = (long / count, f64::from(u32::try_from(found.len()).unwrap_or(0)));
    let tool = |depth: f64, soil: &SoilParams, density: f64| Tool {
        rake: way.rake,
        depth: Meters::new(depth),
        slope: Radians::new(0.0),
        width: Meters::new(wide),
        crescents: false,
        unit_weight: PascalsPerMeter::new(density * way.gravity),
        cohesion: soil.cohesion,
        friction: soil.friction,
        tool_friction: soil.steel_friction,
        adhesion: soil.adhesion,
        surcharge: Pascals::new(0.0),
        heaped: Newtons::new(way.carries / met.max(1.0)),
        density: kn_units::KilogramsPerCubicMeter::new(density),
        speed: MetersPerSecond::new(way.speed),
    };
    let mut sum = [0.0; 3];
    let (mut whole_cut, mut deepest): (Option<Cut>, Option<(Tool, SoilKind)>) = (None, None);
    let (mut deep, mut buried) = (0.0, 0.0);
    let mut add = |cut: Cut, place: f64| {
        let draft = cut.draft.value();
        sum = [sum[0] + draft, sum[1] + cut.vertical.value(), sum[2] + draft * place];
        whole_cut = Some(cut);
    };
    for s in &found {
        let over = mostly(ground, s.ahead).filter(|_| s.loose > 0.0);
        let lies = over.map_or(0.0, |k| k.params().loose_density.value());
        if s.depth > 0.0
            && let Some(kind) = ground.kind_at(s.at, whole(s.height / UNIT.value()))
        {
            let soil = ground.condition(s.at).soil(kind, Meters::new(s.depth));
            let on = Pascals::new(lies * way.gravity * s.loose);
            let bank = |c: CellPos| f64_of(ground.solid_units(c)) * UNIT.value();
            let slope = climbs((s.lip, way.ahead), (s.height + s.depth, s.depth), soil.friction, bank);
            let tool = Tool { surcharge: on, slope, ..tool(s.depth, &soil, soil.bank_density.value()) };
            if let Some(cut) = cut(&tool) {
                add(cut, s.place);
            }
            (deep, buried) = (deep + s.depth, buried + 1.0);
            if deepest.as_ref().is_none_or(|(t, _)| t.depth.value() < s.depth) {
                deepest = Some((tool, kind));
            }
        }
        if let Some(kind) = over {
            let own = kind.params();
            let friction = ground.lies(s.ahead, kind, ground.loose_deep(s.ahead));
            let soil = SoilParams { cohesion: Pascals::new(0.0), adhesion: Pascals::new(0.0), friction, ..*own };
            let top = |c: CellPos| f64_of(ground.solid_units(c)) * UNIT.value() + ground.loose_deep(c).value();
            let slope = climbs((s.lip, way.ahead), (top(s.ahead), s.loose), friction, top);
            let mut tool = Tool { slope, ..tool(s.loose, &soil, lies) };
            if s.depth > 0.0 {
                tool.heaped = Newtons::new(0.0);
            }
            if let Some(cut) = cut(&tool) {
                add(cut, s.place);
            }
        }
    }
    let cut = whole_cut?;
    let out = (way.ends[1] - way.ends[0]) / long.max(1e-9);
    let [near, far] = [(way.ends[0], -out), (way.ends[1], out)].map(|side| flank(ground, way, side, &stood));
    let [draft, vertical, turn] = [sum[0] + near + far, sum[1], sum[2] + far];
    let share = buried / count;
    let bank = deepest.map(|(t, kind)| {
        (Tool { depth: Meters::new(deep / buried), width: Meters::new(long * share), ..t }, kind, share)
    });
    let at = if draft > 0.0 { turn / draft } else { 0.5 };
    Some(Dig { cut: Cut { draft: Newtons::new(draft), vertical: Newtons::new(vertical), ..cut }, at, bank })
}

/// The most the bank carries a lip `thick` pressed down on it with, N, at its depth now.
pub(super) fn bears(ground: &Ground, way: &Way, thick: Meters, stood: impl Fn(CellPos) -> f64) -> f64 {
    let long = (way.ends[1] - way.ends[0]).length();
    let wide = long / f64::from(u32::try_from(strips(long).count()).unwrap_or(1));
    let under = |s: &Strip| {
        let kind = ground.kind_at(s.at, whole(s.height / UNIT.value()))?;
        let soil = ground.condition(s.at).soil(kind, Meters::new(s.depth));
        let weight = PascalsPerMeter::new(soil.bank_density.value() * way.gravity);
        let strip = Footing::new(thick, Meters::new(long));
        let holds = capacity(&strip, Meters::new(s.depth), soil.cohesion, soil.friction, weight);
        Some(holds.value() * thick.value() * wide)
    };
    along(ground, way, stood).iter().filter(|s| s.depth > 0.0).filter_map(under).sum()
}
