//! Where the ground is drawn: the square round everything the bench has on its ground, its bodies and the ground it
//! has made (dug, cut, rutted or heaped), when that fits in [`MOST`]; otherwise the most that is drawn, round the
//! camera's subject or the ground ahead of the camera (`docs/decisions.md` §269, §271).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::land::Window;
use kn_stress::terrain::Site;
use kn_stress::terrain::benches::Bench as TerrainBench;
use kn_terrain_world::{CELL, PATCH_CELLS};

#[cfg(test)]
mod tests;

/// Quads along each side of the height field.
const QUADS: u32 = 160;
/// The margin round what is shown, and the square's least and greatest side, m.
const MARGIN: f64 = 6.0;
const LEAST: f64 = 16.0;
pub(crate) const MOST: f64 = 256.0;
/// How far ahead of the camera the drawn square's middle lies at most when nothing is followed, m.
const REACH: f64 = 0.25 * MOST;

/// A box on the ground: its least and greatest x and z, m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Span {
    pub(crate) lo: [f64; 2],
    pub(crate) hi: [f64; 2],
}

impl Span {
    /// The box from `lo` to `hi`.
    pub(crate) const fn new(lo: [f64; 2], hi: [f64; 2]) -> Self {
        Self { lo, hi }
    }

    /// The box holding both.
    fn join(self, other: Self) -> Self {
        let [[a, b], [c, d]] = [self.lo, other.lo];
        let [[e, f], [g, h]] = [self.hi, other.hi];
        Self { lo: [a.min(c), b.min(d)], hi: [e.max(g), f.max(h)] }
    }

    /// Its longer side, m.
    fn side(self) -> f64 {
        let ([x0, z0], [x1, z1]) = (self.lo, self.hi);
        (x1 - x0).max(z1 - z0)
    }

    /// Its middle.
    fn middle(self) -> [f64; 2] {
        let ([x0, z0], [x1, z1]) = (self.lo, self.hi);
        [0.5 * (x0 + x1), 0.5 * (z0 + z1)]
    }
}

/// The box round everything `site` has on its ground: its bodies (anything under 10⁶ m³, so no ground slab) and
/// its made patches, where the ground has been changed; `None` where it has neither.
pub(crate) fn shown(site: &Site) -> Option<Span> {
    let world = &site.world;
    let bodies = world.bodies().filter_map(|b| {
        let small = world.shape(b).is_some_and(|s| s.volume().value() < 1e6);
        let p = world.pose(b).filter(|_| small)?.position;
        Some(Span::new([p.x, p.z], [p.x, p.z]))
    });
    let ground = site.terrain().world();
    let side = metres(PATCH_CELLS);
    let patches = ground.patch_keys().into_iter().map(|key| {
        let o = key.origin();
        let (x, z) = (metres(o.x), metres(o.z));
        Span::new([x, z], [x + side, z + side])
    });
    bodies.chain(patches).reduce(Span::join)
}

/// `cells` cells, m.
fn metres(cells: i64) -> f64 {
    // Exact: a cell is 2⁻³ m. Nothing lies past ±2³¹ cells (268,000 km).
    i32::try_from(cells).map_or(0.0, |c| f64::from(c) * CELL.value())
}

/// Quads along each side where water runs, a cell to a quad: a gully is a cell or two wide. And where a bench wants more than [`WIDE`] drawn,
/// m, so that what tyres leave on a long road is still seen.
const FINE: u32 = 240;
const WIDE: f64 = 140.0;

/// The ground a bench says is to be drawn of it.
pub(crate) fn round(bench: TerrainBench) -> Option<Span> {
    let ([_, at], side) = bench.looks()?;
    let half = 0.5 * side - MARGIN;
    Some(Span::new([at.x - half, at.z - half], [at.x + half, at.z + half]))
}

/// The ground to draw, in quads: round everything `site` has on it, or round `focus` where that is more than is drawn;
/// where water is let out, round its springs, or what the bench wants shown.
pub(crate) fn window(site: &Site, wants: Option<Span>, focus: [f64; 2]) -> (Window, u32) {
    let springs =
        site.springs().map(|cell| [metres(cell.x), metres(cell.z)]).map(|p| Span::new(p, p)).reduce(Span::join);
    let wide = wants.is_some_and(|w| w.side() > WIDE);
    let quads = if springs.is_some() || wide { FINE } else { QUADS };
    let (west, north, quad) = square(wants.or(springs).or_else(|| shown(site)), focus, quads);
    let half = 0.5 * quad * f64::from(quads);
    (Window { middle: [west + half, north + half], side: 2.0 * half, quad }, quads)
}

/// The square to draw: its west and north edges and its quad's side, m, `quads` of them to a side. The box `shown`, with a margin, where it
/// fits in [`MOST`]; otherwise [`MOST`] round `focus`, the point the camera is on.
pub(crate) fn square(shown: Option<Span>, focus: [f64; 2], quads: u32) -> (f64, f64, f64) {
    let (mid, side) = match shown {
        Some(s) if s.side() + 2.0 * MARGIN <= MOST => (s.middle(), (s.side() + 2.0 * MARGIN).max(LEAST)),
        _ => (focus, MOST),
    };
    let cell = CELL.value();
    let quad = cell * libm::ceil(side / f64::from(quads) / cell);
    let whole = quad * f64::from(quads);
    let [x, z] = mid;
    (x - 0.5 * whole, z - 0.5 * whole, quad)
}

/// The point on the ground the camera at `eye` looking along `forward` is on: where its view meets the ground at
/// `y = 0`, but no further than [`REACH`] ahead; straight ahead [`REACH`] when it looks level or up.
pub(crate) fn ahead(eye: DVec3, forward: Vec3) -> [f64; 2] {
    let level = Vec2::new(forward.x, forward.z);
    let run = level.length();
    let way = level.normalize_or(Vec2::new(0.0, -1.0));
    let reach = if forward.y < 0.0 { (eye.y.max(0.0) * f64::from(run / -forward.y)).min(REACH) } else { REACH };
    [eye.x + reach * f64::from(way.x), eye.z + reach * f64::from(way.y)]
}
