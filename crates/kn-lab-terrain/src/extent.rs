//! Where the ground is drawn: the square round everything the bench has on its ground, its bodies and the ground it
//! has made (dug, cut, rutted or heaped), as far as [`MOST`] (`docs/decisions.md` §269).

use kn_stress::terrain::Site;
use kn_terrain_world::{CELL, PATCH_CELLS};

#[cfg(test)]
mod tests;

/// Quads along each side of the height field.
pub(crate) const QUADS: u32 = 160;
/// The margin round what is shown, and the square's least and greatest side, m.
const MARGIN: f64 = 6.0;
const LEAST: f64 = 16.0;
pub(crate) const MOST: f64 = 256.0;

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

/// The square to draw: its west and north edges and its quad's side, m. The box `shown` with a margin, its side
/// between [`LEAST`] and [`MOST`]; round the origin where nothing is shown.
pub(crate) fn square(shown: Option<Span>) -> (f64, f64, f64) {
    let s = shown.unwrap_or(Span::new([0.0; 2], [0.0; 2]));
    let (mid, side) = (s.middle(), (s.side() + 2.0 * MARGIN).clamp(LEAST, MOST));
    let cell = CELL.value();
    let quad = cell * libm::ceil(side / f64::from(QUADS) / cell);
    let whole = quad * f64::from(QUADS);
    let [x, z] = mid;
    (x - 0.5 * whole, z - 0.5 * whole, quad)
}
