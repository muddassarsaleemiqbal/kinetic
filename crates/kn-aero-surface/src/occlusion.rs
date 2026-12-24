//! The 26-direction occlusion table (§3.1): how much of each panel the air reaches from each of 26 directions, so an
//! engine inside a closed bonnet feels no wind and a pickup's bed hides behind its cab, with no flow solved.
//!
//! Built once per shape (on assembly, a re-split, or a door or bonnet moving): for each direction `d_k` (the 6 axes,
//! 12 face diagonals and 8 corner diagonals, in body axes), every panel is projected onto a 32 × 32 grid across
//! `d_k` and each cell's centre is followed along `d_k` through the panels it crosses in order of depth. A panel's
//! exposure from `d_k` is the mean over the cells it covers of the open fraction in front of it, the product of the
//! porosities of the panels the ray crossed first (0 for a solid panel, a grille's open fraction). A panel smaller than
//! a cell, or not facing `d_k`, is judged by one line back up the flow from its centre stood just off its outer side:
//! along `d_k` for a side face the air runs along, along `d_k` mirrored in its plane for one `d_k` comes from behind
//! (the air reaching its outer side grazes past it). Panels meeting at one depth do not hide each other. It is the
//! geometric visibility a view factor rests on (Modest, *Radiative Heat Transfer*, 3rd ed., 2013, ch. 4),
//! discretised: deterministic, depth ties broken by panel index.
//!
//! At run time the table answers for any direction by blending the three nearest of the 26, weighted by how much
//! nearer each is than the fourth (continuous as the nearest three change; exact on each of the 26).

use std::sync::LazyLock;

use kn_math::{DVec3, det};

use crate::{Panel, Shape};

/// The grid's cells along each side.
const GRID: u32 = 32;
/// A panel whose plane is this close to edge-on to a direction neither covers nor hides anything from it.
const EDGE_ON: f64 = 1e-9;
/// Depths closer than this are the same, m.
const TOUCHING: f64 = 1e-7;
/// How far off its outer side a panel's centre is stood for the point test, m.
const OFFSET: f64 = 1e-4;

/// Each panel's exposure from each of the 26 directions, one byte each (0 to 255).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Occlusion {
    /// `exposed[i · 26 + k]`.
    exposed: Vec<u8>,
}

/// A panel projected across a direction: its centre, its two half-edges, its plane and its porosity.
#[derive(Clone, Copy, Debug)]
struct Shadow {
    centre: [f64; 2],
    edges: [[f64; 2]; 2],
    /// The inverse of the 2 × 2 matrix of the edges, to find a point's coordinates in it.
    inverse: [[f64; 2]; 2],
    point: DVec3,
    normal: DVec3,
    porosity: f64,
}

impl Occlusion {
    /// The table for `shape`'s panels.
    #[must_use]
    pub fn build(shape: &Shape) -> Self {
        let n = shape.panels.len();
        let mut exposed = vec![255_u8; n * 26];
        for (k, d) in directions().iter().enumerate() {
            for (i, e) in from(shape, *d).into_iter().enumerate() {
                if let Some(cell) = exposed.get_mut(i * 26 + k) {
                    *cell = to_byte(e);
                }
            }
        }
        Self { exposed }
    }

    /// Panel `i`'s exposure (0 to 1) to air seen along `view` (body axes; it need not be a unit vector).
    #[must_use]
    pub fn exposure(&self, i: usize, view: DVec3) -> f64 {
        self.seen(i, &View::along(view))
    }

    /// [`Occlusion::exposure`] along a view worked out once for all the panels.
    pub(crate) fn seen(&self, i: usize, view: &View) -> f64 {
        let row = self.exposed.get(i * 26..(i + 1) * 26);
        view.nearest.iter().map(|&(w, k)| w * row.and_then(|r| r.get(k)).map_or(255.0, |&b| f64::from(b))).sum()
    }
}

/// A direction the air is seen along: the three nearest of the 26, the nearest first, and how much nearer each is than the
/// fourth, as shares of the three together over the 255 a stored exposure is of.
#[derive(Clone, Copy, Debug)]
pub(crate) struct View {
    nearest: [(f64, usize); 3],
}

impl View {
    /// Along `view`, which need not be a unit vector.
    pub(crate) fn along(view: DVec3) -> Self {
        static DIRECTIONS: LazyLock<[DVec3; 26]> = LazyLock::new(directions);
        let u = view.normalize_or_zero();
        // The four largest, the first of equals first.
        let mut best = [(f64::NEG_INFINITY, 0); 4];
        for (k, d) in DIRECTIONS.iter().enumerate() {
            // In its place, and those it passes each one down.
            let mut next = (d.dot(u), k);
            if next.0.total_cmp(&best[3].0).is_le() {
                continue;
            }
            let place = best.iter().position(|b| next.0.total_cmp(&b.0).is_gt()).unwrap_or(best.len());
            for slot in best.iter_mut().skip(place) {
                core::mem::swap(slot, &mut next);
            }
        }
        let [a, b, c, fourth] = best;
        let nearest = [a, b, c].map(|(dot, k)| (dot - fourth.0, k));
        let whole = 255.0 * nearest.iter().map(|n| n.0).sum::<f64>();
        // All four as near as each other: any one of them will do.
        let whole = if whole > 0.0 {
            nearest.map(|(w, k)| (w / whole, k))
        } else {
            [(1.0 / 255.0, a.1), (0.0, b.1), (0.0, c.1)]
        };
        Self { nearest: whole }
    }
}

/// The 26 unit directions: axes, face diagonals, corner diagonals, in a fixed order.
fn directions() -> [DVec3; 26] {
    let mut out = [DVec3::ZERO; 26];
    let mut k = 0;
    for x in [-1.0, 0.0, 1.0] {
        for y in [-1.0, 0.0, 1.0] {
            for z in [-1.0, 0.0, 1.0] {
                let d = DVec3::new(x, y, z);
                if d != DVec3::ZERO
                    && let Some(slot) = out.get_mut(k)
                {
                    *slot = d.normalize();
                    k += 1;
                }
            }
        }
    }
    out
}

/// A fraction 0 to 1 as a byte.
fn to_byte(e: f64) -> u8 {
    let scaled = det::clamp(e, 0.0, 1.0) * 255.0 + 0.5;
    (0..=255_u8).rev().find(|&b| f64::from(b) <= scaled).unwrap_or(0)
}

/// The plane across a direction: the direction and two unit vectors across it.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Frame {
    d: DVec3,
    e1: DVec3,
    e2: DVec3,
}

impl Frame {
    /// A point's place on the plane.
    fn project(self, v: DVec3) -> [f64; 2] {
        [v.dot(self.e1), v.dot(self.e2)]
    }
}

/// Every panel's exposure from direction `d`.
fn from(shape: &Shape, d: DVec3) -> Vec<f64> {
    let e1 = d.any_orthonormal_vector();
    let frame = Frame { d, e1, e2: d.cross(e1) };
    let shadows: Vec<Option<Shadow>> = shape.panels.iter().map(|p| Shadow::new(p, frame)).collect();
    let (lo, hi) = bounds(&shadows);
    let cells = f64::from(GRID);
    let size = [(hi[0] - lo[0]) / cells, (hi[1] - lo[1]) / cells];
    let mut seen = vec![0.0; shadows.len()];
    let mut covered = vec![0_u32; shadows.len()];
    let mut hits: Vec<(f64, usize)> = Vec::new();
    for a in 0..GRID {
        for b in 0..GRID {
            let at = [lo[0] + (f64::from(a) + 0.5) * size[0], lo[1] + (f64::from(b) + 0.5) * size[1]];
            for (i, open) in ray(&shadows, at, frame, &mut hits) {
                if let (Some(s), Some(c)) = (seen.get_mut(i), covered.get_mut(i)) {
                    *s += open;
                    *c += 1;
                }
            }
        }
    }
    let mut out = Vec::with_capacity(shadows.len());
    for (i, p) in shape.panels.iter().enumerate() {
        let count = covered.get(i).copied().unwrap_or(0);
        let facing = p.normal.dot(d);
        let e = if facing < 0.0 && count > 0 {
            seen.get(i).copied().unwrap_or(0.0) / f64::from(count)
        } else {
            // Air from behind a panel reaches its outer side grazing past it: the direction mirrored in its plane.
            let grazing = if facing > 0.0 { d - p.normal * (2.0 * facing) } else { d };
            point(&shape.panels, p.centroid + p.normal * OFFSET, grazing)
        };
        out.push(e);
    }
    out
}

/// The open fraction upstream of a point for air moving along `d`: the product of the porosities of the panels the
/// line back up the flow crosses.
fn point(panels: &[Panel], at: DVec3, d: DVec3) -> f64 {
    let mut open = 1.0;
    for p in panels {
        let across = p.normal.dot(d);
        if across.abs() <= EDGE_ON {
            continue;
        }
        let t = (p.centroid - at).dot(p.normal) / across;
        if t < 0.0 && p.contains(at + d * t) {
            open *= det::clamp(p.porosity, 0.0, 1.0);
        }
    }
    open
}

/// The panels the ray through `at` crosses, in order of depth, each with the open fraction in front of it (`hits`
/// is scratch).
fn ray(shadows: &[Option<Shadow>], at: [f64; 2], frame: Frame, hits: &mut Vec<(f64, usize)>) -> Vec<(usize, f64)> {
    hits.clear();
    let origin = frame.e1 * at[0] + frame.e2 * at[1];
    for (i, s) in shadows.iter().enumerate() {
        if let Some(s) = s
            && s.contains(at)
        {
            hits.push(((s.point - origin).dot(s.normal) / frame.d.dot(s.normal), i));
        }
    }
    hits.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    // Panels meeting at the same depth (two faces along their shared edge) do not hide each other.
    let (mut open, mut level, mut ahead) = (1.0, f64::MIN, 1.0);
    let mut out = Vec::with_capacity(hits.len());
    for &(depth, i) in hits.iter() {
        if depth > level + TOUCHING {
            (level, ahead) = (depth, open);
        }
        out.push((i, ahead));
        open *= shadows.get(i).and_then(|s| s.map(|s| s.porosity)).unwrap_or(0.0);
    }
    out
}

/// The 2D box holding every shadow.
fn bounds(shadows: &[Option<Shadow>]) -> ([f64; 2], [f64; 2]) {
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for s in shadows.iter().flatten() {
        let [a, b] = s.edges;
        for (sa, sb) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let corner = [s.centre[0] + sa * a[0] + sb * b[0], s.centre[1] + sa * a[1] + sb * b[1]];
            lo = [lo[0].min(corner[0]), lo[1].min(corner[1])];
            hi = [hi[0].max(corner[0]), hi[1].max(corner[1])];
        }
    }
    if lo[0] > hi[0] { ([0.0; 2], [1.0; 2]) } else { (lo, hi) }
}

impl Shadow {
    /// Panel `p` projected across the frame's direction; `None` if it is edge-on.
    fn new(p: &Panel, frame: Frame) -> Option<Self> {
        if p.normal.dot(frame.d).abs() <= EDGE_ON {
            return None;
        }
        let [h0, h1] = p.half;
        let (a, b) = (frame.project(h0), frame.project(h1));
        let det = a[0] * b[1] - a[1] * b[0];
        if det.abs() <= EDGE_ON {
            return None;
        }
        let inverse = [[b[1] / det, -b[0] / det], [-a[1] / det, a[0] / det]];
        Some(Self {
            centre: frame.project(p.centroid),
            edges: [a, b],
            inverse,
            point: p.centroid,
            normal: p.normal,
            porosity: det::clamp(p.porosity, 0.0, 1.0),
        })
    }

    /// Whether 2D point `at` falls inside the shadow.
    fn contains(&self, at: [f64; 2]) -> bool {
        let (x, y) = (at[0] - self.centre[0], at[1] - self.centre[1]);
        let [[i00, i01], [i10, i11]] = self.inverse;
        let (s, t) = (i00 * x + i01 * y, i10 * x + i11 * y);
        s.abs() <= 1.0 && t.abs() <= 1.0
    }
}

#[cfg(test)]
mod tests;
