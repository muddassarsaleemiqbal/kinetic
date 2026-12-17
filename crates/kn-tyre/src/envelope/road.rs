//! The road the cams roll over: the terrain's samples on a grid and the road's edges as line features.
//!
//! Kerbs come from road geometry, not terrain cells (`tyres.md` §5.1): a 0.125 m cell turns a 10 cm kerb into a 38°
//! ramp. `PatchSample` does not carry them yet, so this is the seam (§174): the coupling hands the tyre each edge
//! near the patch as a line in the patch's frame (forward, right) with the rise across it, and the tyre adds the edge's
//! two corners to each row's profile exactly where the row crosses it.

use kn_terrain_contact::MAX_SAMPLES;
use kn_units::Meters;

use super::cam::TandemCam;

/// The most road edges one patch reads.
pub const MAX_EDGES: usize = 4;

/// The most points in one row's profile: four samples and two corners an edge.
const ROW: usize = 4 + 2 * MAX_EDGES;

/// A road edge near the patch: a kerb, step or slab edge, as a line in the patch's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadEdge {
    /// A point on it, (forward, right).
    pub point: [f64; 2],
    /// The unit normal in the ground plane pointing to its high side, (forward, right).
    pub normal: [f64; 2],
    /// How much higher the high side stands.
    pub rise: Meters,
}

impl RoadEdge {
    /// The rise it adds at `(x, y)`.
    fn at(&self, x: f64, y: f64) -> f64 {
        let [px, py] = self.point;
        let [nx, ny] = self.normal;
        if (x - px) * nx + (y - py) * ny >= 0.0 { self.rise.value() } else { 0.0 }
    }

    /// Where row `y` crosses it, if it does.
    fn crossing(&self, y: f64) -> Option<f64> {
        let [px, py] = self.point;
        let [nx, ny] = self.normal;
        if nx.abs() < 1e-9 {
            return None;
        }
        Some(px - (y - py) * ny / nx)
    }
}

/// The effective road plane under the hub.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EffectiveRoad {
    /// Its height, relative to the samples' datum.
    pub height: Meters,
    /// Its longitudinal slope `tan β_eff`, rising forward.
    pub slope: f64,
    /// Its cross slope `tan γ_road`, rising to the right.
    pub cross: f64,
}

/// The sample grid of a tyre: `n × n` points (3, or 4 past 0.45 m wide), forward over `±reach` and across the tread
/// `tread` wide, row by row from left to right. Returns the offsets as `PatchQuery` takes them and the count.
#[must_use]
pub fn layout(reach: Meters, tread: Meters, wide: bool) -> ([(Meters, Meters); MAX_SAMPLES], u8) {
    let n: u8 = if wide { 4 } else { 3 };
    let mut out = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
    let span = |i: u8, half: f64| half * (2.0 * f64::from(i) / f64::from(n - 1) - 1.0);
    for (k, slot) in out.iter_mut().enumerate().take(usize::from(n * n)) {
        let k = u8::try_from(k).unwrap_or(0);
        let (row, col) = (k / n, k % n);
        *slot = (Meters::new(span(col, reach.value())), Meters::new(span(row, 0.5 * tread.value())));
    }
    (out, n * n)
}

impl TandemCam {
    /// The effective road from the samples `heights` at `offsets` (the first `count`, laid out by [`layout`]) and the
    /// road's `edges`. `None` if the grid is not square or the cams see nothing.
    #[must_use]
    pub fn effective(
        &self,
        offsets: &[(Meters, Meters)],
        heights: &[Meters],
        count: u8,
        edges: &[RoadEdge],
    ) -> Option<EffectiveRoad> {
        let n = match count {
            9 => 3,
            16 => 4,
            _ => return None,
        };
        let edges = edges.get(..edges.len().min(MAX_EDGES))?;
        let (mut height, mut slope, mut weights) = (0.0, 0.0, 0.0);
        let (mut first, mut last) = ((0.0, 0.0), (0.0, 0.0));
        for row in 0..n {
            let cells = offsets.get(row * n..row * n + n)?;
            let zs = heights.get(row * n..row * n + n)?;
            let y = cells.first()?.1.value();
            let mut points = [(0.0, 0.0); ROW];
            let used = profile(cells, zs, y, edges, &mut points);
            let (w, s) = self.row(points.get(..used)?)?;
            height += w;
            slope += s;
            weights += 1.0;
            if row == 0 {
                first = (y, w);
            }
            last = (y, w);
        }
        let span = last.0 - first.0;
        let cross = if span.abs() > 1e-9 { (last.1 - first.1) / span } else { 0.0 };
        Some(EffectiveRoad { height: Meters::new(height / weights), slope: slope / weights, cross })
    }
}

/// Fills `out` with one row's profile at lateral `y`, sorted by `x`: the samples with the edges' rises, and each edge's
/// two corners where the row crosses it. Returns how many points it wrote.
fn profile(
    cells: &[(Meters, Meters)],
    zs: &[Meters],
    y: f64,
    edges: &[RoadEdge],
    out: &mut [(f64, f64); ROW],
) -> usize {
    let rise = |x: f64| edges.iter().map(|e| e.at(x, y)).sum::<f64>();
    let base = |x: f64| {
        let mut z = zs.first().map_or(0.0, |z| z.value());
        for (pair, zp) in cells.windows(2).zip(zs.windows(2)) {
            let ([a, b], [za, zb]) = (pair, zp) else { continue };
            let (x0, x1) = (a.0.value(), b.0.value());
            if x >= x0 && x1 > x0 {
                z = za.value() + (zb.value() - za.value()) * ((x - x0) / (x1 - x0)).min(1.0);
            }
        }
        z
    };
    let mut used = 0;
    let mut push = |x: f64, z: f64| {
        if let Some(slot) = out.get_mut(used) {
            *slot = (x, z);
            used += 1;
        }
    };
    for (c, z) in cells.iter().zip(zs) {
        let x = c.0.value();
        push(x, z.value() + rise(x));
    }
    for e in edges {
        let Some(x) = e.crossing(y) else { continue };
        let others = rise(x) - e.at(x, y);
        let (b, r) = (base(x), e.rise.value());
        // The low corner then the high one, in the order the row meets them going forward.
        let up = e.normal.first().copied().unwrap_or(0.0) > 0.0;
        let (z0, z1) = if up { (b + others, b + others + r) } else { (b + others + r, b + others) };
        push(x, z0);
        push(x, z1);
    }
    let pts = out.get_mut(..used).unwrap_or(&mut []);
    pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    used
}
