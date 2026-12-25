//! Where a rigid body touches the ground's columns (`terrain.md` §6.2 item 3).
//!
//! Each cell is a solid prism from its surface down to −∞, never a sheet, so a thin part cannot pass through it. Only
//! a prism's exposed faces count: its top, and a side whose neighbour is lower at that height. A face shared with a
//! neighbour as high is inside the ground, and a contact there would be the "ghost" bump a body sliding across flush
//! cells catches on (the internal-edge problem of meshes and height fields). A box is tested both ways: points along
//! its edges, at most half a cell apart, against the prisms, and the prisms' exposed top corners against the box; each
//! pair's separation is taken along the exposed face that frees it soonest. A sphere is tested exactly against each prism under it, by its closest point.

use kn_math::{DQuat, DVec3};
use kn_terrain_world::{CELL, CellPos, UNIT, World};
use kn_units::{Meters, floor_i64};

use crate::cutter::f64_of;

/// One place a body touches or nearly touches the ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Touch {
    /// The point on the body, world.
    pub point: DVec3,
    /// The way the ground pushes the body, world, unit.
    pub normal: DVec3,
    /// The distance to touching along the normal: negative where they overlap.
    pub gap: f64,
    /// A key that names the same touch from step to step: the feature and where it is, to the millimetre, in the
    /// body's frame for the body's points and in the world for the ground's.
    pub key: (u8, [i64; 3]),
}

/// The ground's columns as a body stands on them.
#[derive(Clone, Copy)]
pub(crate) struct Columns<'a> {
    pub ground: &'a World,
    /// Whether only the bank bears it: a body so heavy for its size that loose soil parts round it.
    pub firm: bool,
}

/// The heights of the columns under a body and one cell round it, each read once (`docs/decisions.md` §1271).
struct Window {
    from: CellPos,
    across: i64,
    heights: Vec<f64>,
}

impl Window {
    /// The columns of `ground` from `lo` to `hi` (x and z) and one cell round them.
    fn over(ground: Columns, lo: DVec3, hi: DVec3) -> Self {
        // No further out than any world goes, for a body that has gone there.
        let bounded = |p: DVec3| p.clamp(DVec3::splat(-FARTHEST), DVec3::splat(FARTHEST));
        let [a, b] = [lo, hi].map(bounded).map(|p| CellPos::under(Meters::new(p.x), Meters::new(p.z)));
        let from = CellPos::new(a.x - 1, a.z - 1);
        let (across, down) = (b.x - a.x + 3, b.z - a.z + 3);
        let height = |(solid, loose): (i64, f64)| {
            let units = if ground.firm { f64_of(solid) } else { i32::try_from(solid).map_or(0.0, f64::from) + loose };
            units * UNIT.value()
        };
        let heights = ground.ground.heights(from, [across, down]).into_iter().map(height).collect();
        Self { from, across, heights }
    }

    /// The height of `cell`'s column, m; no ground outside the window.
    fn height(&self, cell: CellPos) -> f64 {
        let (x, z) = (cell.x - self.from.x, cell.z - self.from.z);
        let at = if (0..self.across).contains(&x) { usize::try_from(z * self.across + x).ok() } else { None };
        at.and_then(|i| self.heights.get(i)).copied().unwrap_or(f64::NEG_INFINITY)
    }

    /// The prisms not in the outermost ring that end no lower than `least` and stand over a neighbour, row by row: what others have of corners is shared.
    fn stepped(&self, least: f64) -> impl Iterator<Item = Prism> {
        let across = usize::try_from(self.across).unwrap_or(1);
        let row = move |n: usize| self.heights.get(n * across..(n + 1) * across).unwrap_or(&[]);
        let rows = self.heights.len() / across;
        (1..rows.saturating_sub(1)).zip(1i64..).flat_map(move |(n, z)| {
            let round = row(n - 1).iter().zip(row(n + 1)).skip(1);
            row(n).windows(3).zip(round).zip(1i64..).filter_map(move |((own, (&north, &south)), x)| {
                let &[west, top, east] = own else { return None };
                let sides = [west, east, north, south];
                let cell = CellPos::new(self.from.x + x, self.from.z + z);
                (top >= least && sides.iter().any(|&side| side < top)).then_some(Prism { cell, top, sides })
            })
        })
    }

    /// The highest of them.
    fn highest(&self) -> f64 {
        self.heights.iter().copied().fold(f64::NEG_INFINITY, f64::max)
    }
}

/// The cell side, m.
const SIDE: f64 = CELL.value();

/// How far outside a box's own bounds a point of it may come by rounding, m, with room to spare.
const SLACK: f64 = 1e-6;
/// Past any world, m.
const FARTHEST: f64 = 1e9;

/// A prism's height and its four neighbours', for its exposed faces.
struct Prism {
    cell: CellPos,
    top: f64,
    /// −x, +x, −z, +z.
    sides: [f64; 4],
}

impl Prism {
    fn at(ground: &Window, cell: CellPos) -> Self {
        let h = |dx: i64, dz: i64| ground.height(CellPos::new(cell.x + dx, cell.z + dz));
        Self { cell, top: h(0, 0), sides: [h(-1, 0), h(1, 0), h(0, -1), h(0, 1)] }
    }

    fn lo(&self) -> [f64; 2] {
        [whole(self.cell.x) * SIDE, whole(self.cell.z) * SIDE]
    }

    /// The outward normal of the exposed face nearest to `p` (inside the prism), with its distance: the top's before a side's as near.
    fn exit(&self, p: DVec3) -> (DVec3, f64) {
        let [x0, z0] = self.lo();
        let faces =
            [(-DVec3::X, p.x - x0), (DVec3::X, x0 + SIDE - p.x), (-DVec3::Z, p.z - z0), (DVec3::Z, z0 + SIDE - p.z)];
        let open = faces.into_iter().zip(self.sides).filter(|&(_, next)| next < p.y).map(|(face, _)| face);
        open.fold((DVec3::Y, self.top - p.y), nearer)
    }
}

/// The nearer of two ways out, the first where they are as near.
fn nearer(a: (DVec3, f64), b: (DVec3, f64)) -> (DVec3, f64) {
    if b.1 < a.1 { b } else { a }
}

/// Every touch of a box of half extents `half` at `position`, `rotation`, with the ground, out to `margin` apart.
pub(crate) fn box_touches(ground: Columns, half: DVec3, position: DVec3, rotation: DQuat, margin: f64) -> Vec<Touch> {
    let mut out = Vec::new();
    let r = kn_math::DMat3::from_quat(rotation);
    let extent = r.x_axis.abs() * half.x + r.y_axis.abs() * half.y + r.z_axis.abs() * half.z;
    // A little over it, for a point's own rounding.
    let ground =
        &Window::over(ground, position - extent - DVec3::splat(SLACK), position + extent + DVec3::splat(SLACK));
    // Nothing over this touches the ground, a point's own rounding let in.
    let over = ground.highest() + margin + SLACK;
    if position.y - extent.y > over {
        return out;
    }
    let world_of = |l: DVec3| position + rotation * l;
    // The body's points: along its twelve edges, at most half a cell apart.
    for (a, b) in edges(half) {
        if world_of(a).y > over && world_of(b).y > over {
            continue;
        }
        let n = steps((b - a).length() / (0.5 * SIDE));
        for i in 0..=n {
            let l = a.lerp(b, f64::from(i) / f64::from(n));
            if let Some(t) = point_in_ground(ground, world_of(l), margin) {
                out.push(Touch { key: (0, mm(l)), ..t });
            }
        }
    }
    // The ground's exposed top corners inside the box.
    let inverse = rotation.inverse();
    let [lo, hi] = [position - extent, position + extent].map(|p| CellPos::under(Meters::new(p.x), Meters::new(p.z)));
    let under = |c: CellPos| (lo.x..=hi.x).contains(&c.x) && (lo.z..=hi.z).contains(&c.z);
    // A prism that ends under the box has no corner in it.
    for prism in ground.stepped(position.y - extent.y).filter(|prism| under(prism.cell)) {
        let [x0, z0] = prism.lo();
        for (k, (cx, cz)) in [(0, 0), (1, 0), (0, 1), (1, 1)].into_iter().enumerate() {
            let side_x = if cx == 0 { prism.sides[0] } else { prism.sides[1] };
            let side_z = if cz == 0 { prism.sides[2] } else { prism.sides[3] };
            if side_x >= prism.top && side_z >= prism.top {
                continue;
            }
            let g = DVec3::new(x0 + f64::from(cx) * SIDE, prism.top, z0 + f64::from(cz) * SIDE);
            let q = inverse * (g - position);
            if q.x.abs() > half.x || q.y.abs() > half.y || q.z.abs() > half.z {
                continue;
            }
            // The box moves along `d` to free the corner: up, or out past an exposed side at that corner.
            let east = (side_x < prism.top).then_some(if cx == 0 { -DVec3::X } else { DVec3::X });
            let south = (side_z < prism.top).then_some(if cz == 0 { -DVec3::Z } else { DVec3::Z });
            let ways = [Some(DVec3::Y), east, south].into_iter().flatten();
            let best = ways.map(|d| (d, exit(q, inverse * -d, half))).fold((DVec3::Y, f64::INFINITY), nearer);
            let key = (1 + u8::try_from(k).unwrap_or(0), mm(g));
            out.push(Touch { point: g, normal: best.0, gap: -best.1, key });
        }
    }
    out
}

/// The touch of a sphere of `radius` centred at `centre` with each prism under it, out to `margin` apart.
pub(crate) fn sphere_touches(ground: Columns, radius: f64, centre: DVec3, margin: f64) -> Vec<Touch> {
    let reach = DVec3::new(radius + margin, 0.0, radius + margin);
    let ground = &Window::over(ground, centre - reach, centre + reach);
    let mut out = Vec::new();
    for cell in cells_under(centre - reach, centre + reach) {
        let prism = Prism::at(ground, cell);
        let [x0, z0] = prism.lo();
        let q = DVec3::new(centre.x.clamp(x0, x0 + SIDE), centre.y.min(prism.top), centre.z.clamp(z0, z0 + SIDE));
        let d = centre - q;
        let (normal, gap) = if d.length() > 1e-12 {
            // Outside: the closest point, unless it is on a face or edge shared with a neighbour at least as high.
            let shared = [(q.x <= x0 && centre.x < x0, 0), (q.x >= x0 + SIDE && centre.x > x0 + SIDE, 1)]
                .into_iter()
                .chain([(q.z <= z0 && centre.z < z0, 2), (q.z >= z0 + SIDE && centre.z > z0 + SIDE, 3)])
                .any(|(on, i)| on && prism.sides.get(i).is_none_or(|&h| h >= q.y));
            if shared {
                continue;
            }
            (d / d.length(), d.length() - radius)
        } else {
            // The centre is inside the prism: out by the nearest exposed face.
            let (n, depth) = prism.exit(centre);
            (n, -depth - radius)
        };
        if gap < margin {
            let key = (5, [cell.x, cell.z, 0]);
            out.push(Touch { point: centre - normal * radius, normal, gap, key });
        }
    }
    out
}

/// The touch of the body's point `p` with the prism it is over, if it is within `margin` of it.
fn point_in_ground(ground: &Window, p: DVec3, margin: f64) -> Option<Touch> {
    let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
    if p.y >= ground.height(cell) + margin {
        return None;
    }
    let prism = Prism::at(ground, cell);
    if p.y >= prism.top {
        return Some(Touch { point: p, normal: DVec3::Y, gap: p.y - prism.top, key: (0, [0; 3]) });
    }
    let (normal, depth) = prism.exit(p);
    Some(Touch { point: p, normal, gap: -depth, key: (0, [0; 3]) })
}

/// How far a point `q` inside a box of half extents `half` goes along `u` (box axes, unit) to leave it.
fn exit(q: DVec3, u: DVec3, half: DVec3) -> f64 {
    let along = |q: f64, u: f64, h: f64| {
        if u > 1e-12 {
            (h - q) / u
        } else if u < -1e-12 {
            (-h - q) / u
        } else {
            f64::INFINITY
        }
    };
    along(q.x, u.x, half.x).min(along(q.y, u.y, half.y)).min(along(q.z, u.z, half.z))
}

/// A box's twelve edges, as their ends in its own axes.
fn edges(h: DVec3) -> Vec<(DVec3, DVec3)> {
    let c = |x: f64, y: f64, z: f64| DVec3::new(x * h.x, y * h.y, z * h.z);
    let mut out = Vec::new();
    for s in [-1.0, 1.0] {
        for t in [-1.0, 1.0] {
            out.push((c(-1.0, s, t), c(1.0, s, t)));
            out.push((c(s, -1.0, t), c(s, 1.0, t)));
            out.push((c(s, t, -1.0), c(s, t, 1.0)));
        }
    }
    out
}

/// The cells under the box from `lo` to `hi` (x and z), in order.
fn cells_under(lo: DVec3, hi: DVec3) -> Vec<CellPos> {
    let a = CellPos::under(Meters::new(lo.x), Meters::new(lo.z));
    let b = CellPos::under(Meters::new(hi.x), Meters::new(hi.z));
    let mut out = Vec::new();
    for z in a.z..=b.z {
        for x in a.x..=b.x {
            out.push(CellPos::new(x, z));
        }
    }
    out
}

/// The whole number of pieces, at least one, that cut a length `x` units long into pieces of at most one unit (`x`
/// up to 4,096).
fn steps(x: f64) -> u32 {
    let x = x.clamp(0.0, 4_096.0);
    (1u32..).find(|&n| f64::from(n) >= x).unwrap_or(1)
}

/// `n` as an `f64`, exact for any cell coordinate a world holds (|n| < 2⁵³).
fn whole(n: i64) -> f64 {
    let hi = i32::try_from(n >> 26).unwrap_or(if n < 0 { i32::MIN } else { i32::MAX });
    let lo = i32::try_from(n & 0x3FF_FFFF).unwrap_or(0);
    f64::from(hi) * 67_108_864.0 + f64::from(lo)
}

/// A point to the millimetre, as a key.
fn mm(p: DVec3) -> [i64; 3] {
    [integer(p.x * 1000.0), integer(p.y * 1000.0), integer(p.z * 1000.0)]
}

/// `v` rounded to a whole number, (|v| bounded to 2⁵²).
fn integer(v: f64) -> i64 {
    let a = libm::round(v.abs()).min(4_503_599_627_370_495.0);
    let n = floor_i64(a).unwrap_or(0);
    if v < 0.0 { -n } else { n }
}
