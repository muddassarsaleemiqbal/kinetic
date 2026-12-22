//! A panel's deform cage (`damage-wear-impacts.md` §4.1–4.3): a coarse triangle net over the panel, 15–25 cm between
//! its vertices, pinned where the panel meets its frame. A strike's dent ([`Panel::strike`]) is laid onto it as a
//! smooth bell of the dent's depth over the panel's reach, `w (1 − (r/R)²)²`, inward along the panel's normal; a vertex
//! keeps the deepest it has been pushed (the dent is plastic), stops at what stands behind it (the backing's
//! clearance), and a pinned one never moves. Where the membrane strain at a vertex, `½ (w/R)²`, passes the panel's
//! ductility, the triangles round it tear; a sharp punch tears the triangles nearest it until their area covers its
//! plug; a brittle panel's splinter tears those within half its reach. The torn triangles' area is the hole the world
//! sees (a hull's breach, a tank's leak).
//!
//! The render mesh hangs on it by barycentric weights ([`Cage::bind`], [`Cage::place`]), and the collider follows it
//! once a vertex has moved 2 mm since the collider last took it ([`Cage::moved`], [`Cage::sync`]).

use kn_math::DVec3;
use kn_units::{Joules, Meters, Newtons, SquareMeters};

use crate::dent::{Panel, Punch};

/// How far a vertex moves before the collider must take the cage again, m (§4.3).
pub const SYNC: f64 = 0.002;

/// Where a render vertex hangs on the cage: a triangle and its barycentric weights.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Binding {
    /// The triangle.
    pub triangle: usize,
    /// Its three vertices' weights.
    pub weights: [f64; 3],
    /// How far the point stood off the triangle's plane at rest, along its normal, m.
    pub offset: f64,
}

/// A panel's deform cage.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cage {
    /// The vertices at rest, the panel's own frame.
    rest: Vec<DVec3>,
    /// Each vertex's outward normal, unit.
    normal: Vec<DVec3>,
    /// Each vertex's plastic depth inward, m.
    depth: Vec<f64>,
    /// Each vertex's room before it meets what stands behind it, m.
    clearance: Vec<f64>,
    /// Whether each vertex is pinned to the frame.
    pinned: Vec<bool>,
    /// The triangles.
    triangles: Vec<[usize; 3]>,
    /// Whether each triangle is torn.
    torn: Vec<bool>,
    /// The vertices where the collider last took them.
    synced: Vec<DVec3>,
}

impl Cage {
    /// A flat rectangular panel `width` × `height` in its own xy plane, centred on its origin, its outward normal +z,
    /// cut into `across` × `down` cells of two triangles each, pinned all round its edge, with `clearance` behind
    /// every vertex.
    #[must_use]
    pub fn flat(width: f64, height: f64, across: usize, down: usize, clearance: f64) -> Self {
        let (across, down) = (across.max(1), down.max(1));
        let mut rest = Vec::with_capacity((across + 1) * (down + 1));
        let mut pinned = Vec::with_capacity(rest.capacity());
        let fraction =
            |i: usize, n: usize| f64::from(u32::try_from(i).unwrap_or(0)) / f64::from(u32::try_from(n).unwrap_or(1));
        for j in 0..=down {
            for i in 0..=across {
                rest.push(DVec3::new((fraction(i, across) - 0.5) * width, (fraction(j, down) - 0.5) * height, 0.0));
                pinned.push(i == 0 || j == 0 || i == across || j == down);
            }
        }
        let at = |i: usize, j: usize| j * (across + 1) + i;
        let mut triangles = Vec::with_capacity(2 * across * down);
        for j in 0..down {
            for i in 0..across {
                triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
                triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        let n = rest.len();
        Self {
            synced: rest.clone(),
            rest,
            normal: vec![DVec3::Z; n],
            depth: vec![0.0; n],
            clearance: vec![clearance.max(0.0); n],
            pinned,
            torn: vec![false; triangles.len()],
            triangles,
        }
    }

    /// Its vertices now.
    #[must_use]
    pub fn positions(&self) -> Vec<DVec3> {
        self.rest.iter().zip(&self.normal).zip(&self.depth).map(|((&p, &n), &d)| p - n * d).collect()
    }

    /// Its vertices' plastic depths, m.
    #[must_use]
    pub fn depths(&self) -> &[f64] {
        &self.depth
    }

    /// Its triangles and whether each is torn.
    pub fn triangles(&self) -> impl Iterator<Item = ([usize; 3], bool)> + '_ {
        self.triangles.iter().copied().zip(self.torn.iter().copied())
    }

    /// The depth the panel already has at `at`, from its nearest vertex, m.
    pub(crate) fn depth_at(&self, at: DVec3) -> f64 {
        let mut best = (f64::INFINITY, 0.0);
        for (p, &d) in self.rest.iter().zip(&self.depth) {
            let r = p.distance_squared(at);
            if r < best.0 {
                best = (r, d);
            }
        }
        best.1
    }

    /// A triangle's area at rest, m².
    fn area(&self, t: [usize; 3]) -> f64 {
        let p = |i: usize| self.rest.get(i).copied().unwrap_or(DVec3::ZERO);
        0.5 * (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0])).length()
    }

    /// A triangle's centre at rest.
    fn centre(&self, t: [usize; 3]) -> DVec3 {
        let p = |i: usize| self.rest.get(i).copied().unwrap_or(DVec3::ZERO);
        (p(t[0]) + p(t[1]) + p(t[2])) / 3.0
    }

    /// `work` of plastic work into `panel` at `at` (the panel's frame): deepens the dent there by the panel's own
    /// law and lays it onto the vertices within its reach, tearing or splintering where the panel does. Gives the dent
    /// depth at the point, m.
    pub fn strike(&mut self, panel: &Panel, at: DVec3, work: Joules) -> f64 {
        let dent = panel.strike(Meters::new(self.depth_at(at)), work);
        let (w, reach) = (dent.depth.value(), panel.reach.value());
        if reach > 0.0 {
            for i in 0..self.rest.len() {
                let (Some(&p), Some(&pin)) = (self.rest.get(i), self.pinned.get(i)) else { continue };
                let s = (p.distance_squared(at) / (reach * reach)).min(1.0);
                let bell = (1.0 - s) * (1.0 - s);
                let room = self.clearance.get(i).copied().unwrap_or(0.0);
                if let Some(d) = self.depth.get_mut(i) {
                    *d = if pin { 0.0 } else { d.max(w * bell).min(room) };
                }
            }
        }
        if dent.torn {
            let limit = panel.ductility;
            let strained = |d: f64| reach > 0.0 && 0.5 * (d / reach) * (d / reach) > limit;
            self.tear_where(|c, t| t.iter().any(|&v| strained(c.depth.get(v).copied().unwrap_or(0.0))));
        }
        if dent.splintered {
            self.tear_where(|c, t| c.centre(t).distance(at) <= 0.5 * reach);
        }
        w
    }

    /// Tears every triangle `pick` chooses.
    fn tear_where(&mut self, pick: impl Fn(&Self, [usize; 3]) -> bool) {
        let chosen: Vec<bool> = self.triangles.iter().map(|&t| pick(self, t)).collect();
        for (torn, chosen) in self.torn.iter_mut().zip(chosen) {
            *torn |= chosen;
        }
    }

    /// A sharp `punch` at `at` with `force`: past the panel's tearing force, tears the triangles nearest it, nearest
    /// first, until their area covers the plug. Gives the plug's area, m² (0 when it holds).
    pub fn punch(&mut self, panel: &Panel, at: DVec3, punch: Punch, force: Newtons) -> f64 {
        let plug = panel.hole(punch, force).value();
        if plug <= 0.0 {
            return 0.0;
        }
        let mut order: Vec<(f64, usize)> =
            self.triangles.iter().enumerate().map(|(k, &t)| (self.centre(t).distance_squared(at), k)).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut covered = 0.0;
        for (_, k) in order {
            if covered >= plug {
                break;
            }
            let Some(&t) = self.triangles.get(k) else { continue };
            if let Some(torn) = self.torn.get_mut(k) {
                *torn = true;
            }
            covered += self.area(t);
        }
        plug
    }

    /// The hole: the torn triangles' area, m².
    #[must_use]
    pub fn hole(&self) -> SquareMeters {
        SquareMeters::new(self.triangles().filter(|(_, torn)| *torn).map(|(t, _)| self.area(t)).fold(0.0, |a, b| a + b))
    }

    /// Whether any vertex has moved [`SYNC`] or more since the collider last took the cage.
    #[must_use]
    pub fn moved(&self) -> bool {
        self.positions().iter().zip(&self.synced).any(|(p, q)| p.distance(*q) >= SYNC)
    }

    /// Hands the collider the vertices now, and remembers them.
    pub fn sync(&mut self) -> &[DVec3] {
        self.synced = self.positions();
        &self.synced
    }

    /// Hangs a render point (the panel's frame, at rest) on the triangle under it, by its projection onto the
    /// triangles' planes; `None` for a cage with no triangles.
    #[must_use]
    pub fn bind(&self, point: DVec3) -> Option<Binding> {
        let mut best: Option<(f64, Binding)> = None;
        for (k, &t) in self.triangles.iter().enumerate() {
            let p = |i: usize| self.rest.get(i).copied().unwrap_or(DVec3::ZERO);
            let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
            let n = (b - a).cross(c - a);
            let area2 = n.length_squared();
            if area2 <= 0.0 {
                continue;
            }
            let offset = (point - a).dot(n) / n.length();
            let q = point - n * ((point - a).dot(n) / area2);
            let wa = (b - q).cross(c - q).dot(n) / area2;
            let wb = (c - q).cross(a - q).dot(n) / area2;
            let weights = [wa, wb, 1.0 - wa - wb];
            // How far outside the triangle the projection falls: 0 inside.
            let outside = weights.iter().map(|w| (-w).max(0.0)).sum::<f64>();
            let candidate = Binding { triangle: k, weights, offset };
            if best.as_ref().is_none_or(|(o, _)| outside < *o) {
                best = Some((outside, candidate));
            }
        }
        best.map(|(_, b)| b)
    }

    /// Where a bound render point stands now.
    #[must_use]
    pub fn place(&self, binding: Binding) -> DVec3 {
        let Some(&t) = self.triangles.get(binding.triangle) else { return DVec3::ZERO };
        let now = self.positions();
        let p = |i: usize| now.get(i).copied().unwrap_or(DVec3::ZERO);
        let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
        let n = (b - a).cross(c - a).normalize_or_zero();
        a * binding.weights[0] + b * binding.weights[1] + c * binding.weights[2] + n * binding.offset
    }
}

#[cfg(test)]
mod tests;
