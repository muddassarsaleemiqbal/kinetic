//! A vehicle's floor over the road (`docs/design/air-water-aero.md` §1.2 item 5): what the air squeezed under it does. The
//! gap between a floor and the ground is a wide, thin channel, open at its sides, whose height the car's ride, pitch and
//! diffuser set. Where it widens the air ahead of there is drawn through faster, and its pressure falls: a downforce that
//! grows as the car rides lower, and moves with its pitch.
//!
//! **The channel** is potential flow in a thin gap (Widnall & Barrows, "An analytic solution for two- and three-dimensional
//! wings in ground effect", *J. Fluid Mech.* 41, 1970; Katz, *Race Car Aerodynamics*, 1995, ch. 5). With `h(x)` its height, the
//! disturbance `φ` of a stream `V` obeys `∇·(h ∇φ) = −V h'`, is nothing along the nose and the two sides, where the gap opens to
//! the still outside, and leaves at the tail as fast as the base's pressure `C_b` draws it: `(V + φ_x)² = V² (1 − C_b)`. Across
//! the width it is a sum of cosines, each one a tridiagonal solve along the floor, and the pressure is
//! `C_p = 1 − ((V + φ_x)² + φ_y²) / V²`.
//!
//! **A diffuser stalls.** Downforce is most where `h / (b θ) ≈ 0.65`, `b` half the floor's width and `θ` the diffuser's angle, and
//! lower down its flow breaks away and the pull falls off (Ruhrmann & Zhang, "Influence of diffuser angle on a bluff body in
//! ground effect", *J. Fluids Eng.* 125, 2003): under that height a diffuser works as one whose angle falls as the height's
//! square, which puts the most where they measured it.
//!
//! Not in it: the two vortices along the floor's edges, which add a share of their own, the boundary layers, which close a gap
//! of a few centimetres, and wheels in the way.

use kn_math::{DVec3, det};

use crate::panel::{Flow, Panel, Shape, Wrench};

/// Stations along a floor, and the cosines across it.
const STATIONS: usize = 24;
const WAVES: usize = 4;
/// The least a panel's normal points down by to be the floor's, the cosine of 35°.
const DOWN: f64 = 0.82;
/// The height over half the width and the slope at which a diffuser's downforce is most.
const BEST: f64 = 0.65;
/// The shares of its width under which a floor's gap is a channel whole, and over which it is none.
const CLOSE: f64 = 0.25;
const AWAY: f64 = 0.5;
/// The least gap a floor is read at, m.
const LEAST: f64 = 0.01;

/// A shape's floor: its panels that face down.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Floor {
    /// Its middle at [`STATIONS`] and one places from nose to tail, body axes.
    points: Vec<DVec3>,
    /// The body's way ahead, the way across it, and half the floor's width, m.
    ahead: DVec3,
    across: DVec3,
    half: f64,
    /// The panels it is made of, their places in the shape.
    panels: Vec<usize>,
}

/// A floor and the road under it.
#[derive(Clone, Copy, Debug)]
pub struct Over<'a> {
    /// The floor.
    pub floor: &'a Floor,
    /// The road's distance below each of [`Floor::points`], m.
    pub gaps: &'a [f64],
}

impl Floor {
    /// The floor of `shape`, whose body goes `ahead` and stands `up` (unit vectors, body axes). `None` for one that has no
    /// panel facing down.
    #[must_use]
    pub fn of(shape: &Shape, ahead: DVec3, up: DVec3) -> Option<Self> {
        let faces = |p: &Panel| p.normal.dot(up) < -DOWN;
        let panels: Vec<usize> = shape.panels.iter().enumerate().filter(|(_, p)| faces(p)).map(|(i, _)| i).collect();
        let floor: Vec<&Panel> = panels.iter().filter_map(|&i| shape.panels.get(i)).collect();
        let reach = |p: &Panel, way: DVec3| p.half.iter().map(|h| h.dot(way).abs()).sum::<f64>();
        let span = |way: DVec3| {
            floor.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| {
                let (c, r) = (p.centroid.dot(way), reach(p, way));
                (lo.min(c - r), hi.max(c + r))
            })
        };
        let across = ahead.cross(up);
        let ((tail, nose), (left, right)) = (span(ahead), span(across));
        if nose - tail < 1e-3 || right - left < 1e-3 {
            return None;
        }
        let deep = |x: f64| {
            // The floor is its lowest panel there; between two, the nearer's edge.
            let height = |p: &&&Panel| {
                let c = p.centroid;
                let on = det::clamp(x, c.dot(ahead) - reach(p, ahead), c.dot(ahead) + reach(p, ahead));
                c.dot(up) - (on - c.dot(ahead)) * p.normal.dot(ahead) / p.normal.dot(up)
            };
            let away = |p: &&&Panel| det::max((x - p.centroid.dot(ahead)).abs() - reach(p, ahead), 0.0);
            let near = floor.iter().map(|p| away(&p)).fold(f64::MAX, f64::min);
            floor.iter().filter(|p| away(p) <= near + 1e-9).map(|p| height(&p)).fold(f64::MAX, f64::min)
        };
        let middle = across * (0.5 * (left + right));
        let points = (0..=STATIONS).map(|i| {
            let x = nose + (tail - nose) * share(i);
            middle + ahead * x + up * deep(x)
        });
        Some(Self { points: points.collect(), ahead, across, half: 0.5 * (right - left), panels })
    }

    /// Its middle from nose to tail, body axes: where the road under it is asked for.
    #[must_use]
    pub fn points(&self) -> &[DVec3] {
        &self.points
    }

    /// Whether panel `i` of the shape is part of it.
    pub(crate) fn has(&self, i: usize) -> bool {
        self.panels.binary_search(&i).is_ok()
    }
}

/// Place `i` of the stations, from 0 to 1.
fn share(i: usize) -> f64 {
    f64::from(u32::try_from(i).unwrap_or(0)) / f64::from(u32::try_from(STATIONS).unwrap_or(1))
}

impl Over<'_> {
    /// How much of a channel the gap is, from 0 far over the road to 1 close to it.
    pub(crate) fn closed(&self) -> f64 {
        if self.gaps.len() != self.floor.points.len() {
            return 0.0;
        }
        let mean = self.gaps.iter().sum::<f64>() / f64::from(u32::try_from(self.gaps.len()).unwrap_or(1));
        let t = det::clamp((AWAY - mean / (2.0 * self.floor.half)) / (AWAY - CLOSE), 0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }

    /// The channel's load on the floor in `flow`, the pressure behind the body `base` (a coefficient, less than nothing).
    #[must_use]
    pub fn loads(&self, flow: &Flow, base: f64) -> Wrench {
        let (mut total, closed) = (Wrench::default(), self.closed());
        let speed = -flow.air.dot(self.floor.ahead);
        if closed <= 0.0 || speed == 0.0 {
            return total;
        }
        let mut stations: Vec<(DVec3, f64)> =
            self.floor.points.iter().zip(self.gaps).map(|(&p, &g)| (p, det::max(g, LEAST))).collect();
        // Driven backwards, its tail is its nose.
        if speed < 0.0 {
            stations.reverse();
        }
        let gaps = unstalled(&stations, self.floor.half);
        let pressures = pressures(&stations, &gaps, (2.0 * self.floor.half, base));
        let q = 0.5 * flow.density.value() * speed * speed * closed;
        for (pair, cp) in stations.windows(2).zip(pressures) {
            let &[(a, _), (b, _)] = pair else { continue };
            // Its outward side there, down and square to the floor's run, as long as the run is.
            let out = self.floor.across.cross(b - a) * speed.signum();
            let force = -out * (q * cp * 2.0 * self.floor.half);
            total.force += force;
            total.moment += (0.5 * (a + b)).cross(force);
        }
        total
    }
}

/// The gap at each station, a stalled diffuser's cut down: from its narrowest place `h` on, a slope `s` past the best one
/// `s₀ = h / (0.65 b)` widens it as `s₀² / s`, so that lower than its best height a diffuser gives less the lower it is.
fn unstalled(stations: &[(DVec3, f64)], half: f64) -> Vec<f64> {
    let least = stations.iter().map(|s| s.1).fold(f64::MAX, f64::min);
    let best = least / (BEST * half);
    let mut out: Vec<f64> = Vec::with_capacity(stations.len());
    let (mut past, mut before) = (false, None);
    for &(at, gap) in stations {
        let own = match (past, before.zip(out.last().copied())) {
            (true, Some(((from, was), so_far))) => {
                let on = det::max(at.distance(from), 1e-9);
                let slope = (gap - was) / on;
                so_far + on * if slope > best { best * best / slope } else { slope }
            }
            _ => gap,
        };
        past |= gap <= least;
        out.push(det::max(own, LEAST));
        before = Some((at, gap));
    }
    out
}

/// The mean pressure coefficient across a floor `width` m wide between each two stations, the base's behind it.
fn pressures(stations: &[(DVec3, f64)], gaps: &[f64], (width, base): (f64, f64)) -> Vec<f64> {
    let long = |w: &[(DVec3, f64)]| w.first().zip(w.last()).map_or(1.0, |(a, b)| det::max((b.0 - a.0).length(), 1e-6));
    let steps: Vec<f64> = stations.windows(2).map(long).collect();
    // The disturbance's speed at the tail, a share of the stream's.
    let leaves = det::sqrt(1.0 - base) - 1.0;
    // The mean of `(1 + φ_x)² + φ_y²` across the width: 1, twice each wave's mean slope, and half of each wave's squares.
    let mut squares = vec![1.0; steps.len()];
    for n in 0..WAVES {
        let odd = f64::from(u32::try_from(2 * n + 1).unwrap_or(1));
        let k = odd * core::f64::consts::PI / width;
        // 1 = Σ c cos(k y) across the width, y from its middle; and each cosine's own mean is half its `c`.
        let c = 4.0 / (core::f64::consts::PI * odd) * if n.is_multiple_of(2) { 1.0 } else { -1.0 };
        let phi = wave(&steps, gaps, (k, c, leaves));
        for ((sum, step), ends) in squares.iter_mut().zip(&steps).zip(phi.windows(2)) {
            let &[a, b] = ends else { continue };
            let (slope, mean) = ((b - a) / step, 0.5 * (a + b));
            *sum += c * slope + 0.5 * (slope * slope + k * k * mean * mean);
        }
    }
    squares.into_iter().map(|s| 1.0 - s).collect()
}

/// One cosine's strength at each station: `(h φ')' − h k² φ = −c h'`, nothing at the nose and `c leaves` its slope at the tail,
/// by finite volumes and Thomas's elimination.
fn wave(steps: &[f64], gaps: &[f64], (k, c, leaves): (f64, f64, f64)) -> Vec<f64> {
    let at = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.0);
    let n = steps.len();
    let mid = |i: usize| 0.5 * (at(gaps, i) + at(gaps, i + 1));
    // Row `i`: −below φ[i−1] + diagonal φ[i] − above φ[i+1] = right, from station 1 to the tail.
    let (mut ups, mut rights) = (vec![0.0; n + 1], vec![0.0; n + 1]);
    for i in 1..=n {
        let below = mid(i - 1) / at(steps, i - 1);
        let tail = i == n;
        let above = if tail { 0.0 } else { mid(i) / at(steps, i) };
        let cell = 0.5 * (at(steps, i - 1) + if tail { 0.0 } else { at(steps, i) });
        let ahead = if tail { at(gaps, n) } else { mid(i) };
        let own = below + above + at(gaps, i) * k * k * cell;
        let mut right = c * (ahead - mid(i - 1));
        if tail {
            right += at(gaps, n) * c * leaves;
        }
        let pivot = own - below * at(&ups, i - 1);
        let solved = (above / pivot, (right + below * at(&rights, i - 1)) / pivot);
        if let (Some(u), Some(r)) = (ups.get_mut(i), rights.get_mut(i)) {
            (*u, *r) = solved;
        }
    }
    let mut phi = rights;
    for i in (1..n).rev() {
        let next = at(&phi, i + 1);
        if let Some(p) = phi.get_mut(i) {
            *p += at(&ups, i) * next;
        }
    }
    phi
}

#[cfg(test)]
mod tests;
