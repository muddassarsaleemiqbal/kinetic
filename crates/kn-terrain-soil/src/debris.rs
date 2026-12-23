//! Soil and water that run down a hillside together, as a debris flow (`terrain.md` §3.10): how fast, how far, and how deep they come to lie.
//!
//! A sheet of it `h` deep over ground laid out in squares, by the balance of mass and momentum over its depth that such flows are forecast by (S. B. Savage and K. Hutter 1989; O. Hungr
//! 1995): each face passes what V. V. Rusanov's flux gives between the two sheets as they stand over the higher of their grounds, and is pushed by how much higher the one's top
//! stands than the other's, so that what lies still on uneven ground stays still. Gravity is taken along the ground and not along the map.
//!
//! - **Its bed holds it** by A. Voellmy's two terms (1955): a share `μ` of its weight, by which it comes to rest where the ground is flatter than that, and `v² / ξ`, by which it runs no
//!   faster than `√(ξ h (tan β − μ)) cos β`. O. Hungr and S. G. Evans (1996) found `μ` near 0.1 and `ξ` of 500 m/s² for most of 23 great slides, Hong Kong's
//!   engineers take 0.2 and 500 for debris in its valleys (GEO Report 104).
//! - **Nothing is lost:** what leaves a square comes to its neighbour, and no square gives more than it has.

use kn_units::{Meters, MetersPerSecond, Seconds};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// The thinnest sheet that flows, and the slowest that is still flowing, m and m/s.
const THIN: f64 = 1e-3;
const SLOW: f64 = 0.02;
/// The share of a square that a wave may cross in a step.
const COURANT: f64 = 0.25;

/// What it runs like.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Runs {
    /// The share of its weight that its bed's friction takes.
    pub friction: f64,
    /// Voellmy's turbulence, m/s².
    pub turbulent: f64,
}

impl Runs {
    /// Wet debris off a hillside.
    pub const DEBRIS: Self = Self { friction: 0.2, turbulent: 500.0 };
    /// A small to middling snow avalanche on an open slope: SLF's table for them (RAMMS) runs from 0.24 to 0.3 and from 1,350 to 2,000 m/s².
    pub const SNOW: Self = Self { friction: 0.27, turbulent: 1_750.0 };
}

/// A flow over ground in squares, in rows along x.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Debris {
    side: f64,
    count: [usize; 2],
    /// The ground's height at each square, m.
    ground: Vec<f64>,
    /// How deep it lies there, m.
    deep: Vec<f64>,
    /// Its momentum along x and along z, over its density, m²/s.
    goes: Vec<[f64; 2]>,
    runs: Runs,
}

impl Debris {
    /// Over `count` squares, each `side` across, of ground as high as `ground` says, none on it yet.
    #[must_use]
    pub fn new(side: Meters, count: [usize; 2], runs: Runs, ground: impl Fn(usize, usize) -> f64) -> Self {
        let [wide, long] = count;
        let all = wide * long;
        let ground = (0..long).flat_map(|j| (0..wide).map(move |i| (i, j))).map(|(i, j)| ground(i, j)).collect();
        Self { side: side.value(), count, ground, deep: vec![0.0; all], goes: vec![[0.0; 2]; all], runs }
    }

    /// The square `(i, j)`'s place in the rows.
    const fn place(&self, i: usize, j: usize) -> Option<usize> {
        let [wide, long] = self.count;
        if i < wide && j < long { Some(i + wide * j) } else { None }
    }

    /// How deep it lies on the square `(i, j)`.
    #[must_use]
    pub fn depth(&self, i: usize, j: usize) -> Meters {
        Meters::new(self.place(i, j).and_then(|k| self.deep.get(k)).copied().unwrap_or(0.0))
    }

    /// The ground under it there, m.
    #[must_use]
    pub fn ground(&self, i: usize, j: usize) -> Option<f64> {
        self.ground.get(self.place(i, j)?).copied()
    }

    /// Lets `depth` more go there off ground that is as much lower for it.
    pub fn slides(&mut self, i: usize, j: usize, depth: Meters) {
        let Some(k) = self.place(i, j) else { return };
        if let (Some(ground), Some(deep)) = (self.ground.get_mut(k), self.deep.get_mut(k)) {
            *ground -= depth.value();
            *deep += depth.value();
        }
    }

    /// Takes all that lies there away: how deep it was.
    pub fn lift(&mut self, i: usize, j: usize) -> Meters {
        let deep = self.place(i, j).and_then(|k| self.deep.get_mut(k));
        Meters::new(deep.map_or(0.0, core::mem::take))
    }

    /// All of it, m³.
    #[must_use]
    pub fn volume(&self) -> f64 {
        self.deep.iter().sum::<f64>() * self.side * self.side
    }

    /// How fast it goes over the square `(i, j)`, along x and z.
    #[must_use]
    pub fn speed(&self, i: usize, j: usize) -> [MetersPerSecond; 2] {
        self.place(i, j).map_or([0.0; 2], |k| self.flows(k)).map(MetersPerSecond::new)
    }

    /// How fast it goes over square `k`, m/s.
    fn flows(&self, k: usize) -> [f64; 2] {
        let deep = self.deep.get(k).copied().unwrap_or(0.0);
        let goes = self.goes.get(k).copied().unwrap_or_default();
        if deep > THIN { goes.map(|q| q / deep) } else { [0.0; 2] }
    }

    /// Whether any of it still runs.
    #[must_use]
    pub fn runs(&self) -> bool {
        let [wide, long] = self.count;
        (0..long).any(|j| {
            (0..wide)
                .any(|i| self.depth(i, j).value() > 0.02 && self.speed(i, j).iter().any(|v| v.value().abs() > SLOW))
        })
    }

    /// `dt` of it, in as many steps as its waves ask for.
    pub fn step(&mut self, dt: Seconds) {
        let mut left = dt.value();
        while left > 1e-9 {
            let deep = |k: usize| self.deep.get(k).copied().unwrap_or(0.0);
            let wave = |k: usize| {
                self.flows(k).iter().fold(libm::sqrt(G * deep(k)), |all, v| all.max(libm::sqrt(G * deep(k)) + v.abs()))
            };
            let fastest = (0..self.deep.len()).filter(|k| deep(*k) > THIN).map(wave).fold(0.0, f64::max);
            if fastest <= 0.0 {
                return;
            }
            let step = f64::min(COURANT * self.side / fastest, left);
            self.pass(step);
            left -= step;
        }
    }

    /// What crosses the face from square `k` to `on`, its neighbour one `way`: the depth, and the momentum along and across, that `k` loses and `on` gains.
    fn face(&self, way: usize, k: usize, on: usize) -> Crosses {
        let at = |of: &Vec<f64>, k: usize| of.get(k).copied().unwrap_or(0.0);
        let (here, there) = (at(&self.ground, k), at(&self.ground, on));
        let higher = here.max(there);
        let depths = [here + at(&self.deep, k) - higher, there + at(&self.deep, on) - higher].map(|h| h.max(0.0));
        if depths.iter().all(|h| *h <= THIN) {
            return Crosses::default();
        }
        let pick = |v: [f64; 2]| if way == 0 { v } else { [v[1], v[0]] };
        let ([u, v], [un, vn]) = (pick(self.flows(k)), pick(self.flows(on)));
        // Along the ground and not along the map.
        let falls = (here - there) / self.side;
        let g = G / (1.0 + falls * falls);
        let [h, hn] = depths;
        let wave = f64::max(u.abs() + libm::sqrt(g * h), un.abs() + libm::sqrt(g * hn));
        let mean = |a: f64, b: f64, da: f64, db: f64| 0.5 * (a + b) - 0.5 * wave * (db - da);
        // What lies still, no steeper than its bed can hold, does not creep.
        let tops = (here + at(&self.deep, k) - there - at(&self.deep, on)) / self.side;
        let still = [u, v, un, vn].iter().all(|v| *v == 0.0) && tops.abs() <= self.runs.friction;
        // The push of the one's top over the other's, on what stands between them and no more than stands over the higher ground, a half to each.
        let between = f64::min(0.5 * (at(&self.deep, k) + at(&self.deep, on)), h.max(hn));
        let push = 0.5 * g * between * tops * self.side;
        let along = mean(h * u * u, hn * un * un, h * u, hn * un);
        Crosses {
            depth: if still { 0.0 } else { mean(h * u, hn * un, h, hn) },
            along: [along - push, along + push],
            across: mean(h * u * v, hn * un * vn, h * v, hn * vn),
        }
    }

    /// One step of `dt`.
    fn pass(&mut self, dt: f64) {
        let [wide, long] = self.count;
        let over = dt / self.side;
        let mut faces = Vec::new();
        let mut asked = vec![0.0_f64; self.deep.len()];
        for j in 0..long {
            for i in 0..wide {
                let k = i + wide * j;
                for (way, on) in [(0, (i + 1 < wide).then_some(k + 1)), (1, (j + 1 < long).then_some(k + wide))] {
                    let Some(on) = on else { continue };
                    let crosses = self.face(way, k, on);
                    if crosses == Crosses::default() {
                        continue;
                    }
                    if let Some(a) = asked.get_mut(if crosses.depth > 0.0 { k } else { on }) {
                        *a += crosses.depth.abs() * over;
                    }
                    faces.push((way, k, on, crosses));
                }
            }
        }
        // No square gives more than it has.
        let gives: Vec<f64> = asked.iter().zip(&self.deep).map(|(a, h)| if a > h { h / a } else { 1.0 }).collect();
        for (way, k, on, c) in faces {
            let part = c.depth * over * gives.get(if c.depth > 0.0 { k } else { on }).copied().unwrap_or(1.0);
            for (k, sign, along) in [(k, -1.0, c.along[0]), (on, 1.0, c.along[1])] {
                if let (Some(deep), Some(goes)) = (self.deep.get_mut(k), self.goes.get_mut(k)) {
                    *deep = f64::max(*deep + sign * part, 0.0);
                    let push = if way == 0 { [along, c.across] } else { [c.across, along] };
                    *goes = [goes[0] + sign * over * push[0], goes[1] + sign * over * push[1]];
                }
            }
        }
        for k in 0..self.deep.len() {
            self.grips(k, dt);
        }
    }

    /// The bed's hold on what lies on square `k` over `dt`.
    fn grips(&mut self, k: usize, dt: f64) {
        let high = |k: Option<usize>| k.and_then(|k| self.ground.get(k)).copied();
        let here = high(Some(k)).unwrap_or(0.0);
        let steep = |next: usize| {
            let (on, back) = (high(k.checked_add(next)).unwrap_or(here), high(k.checked_sub(next)).unwrap_or(here));
            0.5 * (on - back) / self.side
        };
        let (x, z) = (steep(1), steep(self.count[0]));
        let flat = 1.0 / (1.0 + x * x + z * z);
        let (Some(deep), Some(goes)) = (self.deep.get(k).copied(), self.goes.get_mut(k)) else { return };
        if deep <= THIN {
            *goes = [0.0; 2];
            return;
        }
        let whole = libm::hypot(goes[0], goes[1]);
        let slowed = whole / (1.0 + dt * G * whole / (self.runs.turbulent * deep * deep));
        let left = f64::max(slowed - dt * self.runs.friction * G * deep * flat, 0.0);
        let share = if whole > 0.0 { left / whole } else { 0.0 };
        *goes = goes.map(|q| q * share);
    }
}

/// What crosses a face: depth, and momentum along it as each side feels it and across it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Crosses {
    depth: f64,
    along: [f64; 2],
    across: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(0.05);

    fn f64_of(n: usize) -> f64 {
        f64::from(u32::try_from(n).unwrap())
    }

    /// A sheet 1 m deep on a long 30° slope comes to Voellmy's `√(500 · 1 · (0.577 − 0.2)) cos 30°` along the map, 11.9 m/s.
    #[test]
    fn on_a_long_slope_it_comes_to_its_own_speed() {
        let slope = 30.0_f64.to_radians().tan();
        let mut flow = Debris::new(Meters::new(1.0), [900, 1], Runs::DEBRIS, |i, _| -slope * f64_of(i));
        for i in 0..400 {
            flow.slides(i, 0, Meters::new(1.0));
        }
        let all = flow.volume();
        for _ in 0..600 {
            flow.step(DT);
        }
        let hand = |h: f64| (500.0 * h * (slope - 0.2) / (1.0 + slope * slope)).sqrt();
        let (v, h) = (flow.speed(500, 0)[0].value(), flow.depth(500, 0).value());
        println!("{v:.2} m/s with {h:.2} m, {:.2} by hand", hand(h));
        assert!((v / hand(h) - 1.0).abs() < 0.03, "{v} {h}");
        assert!((flow.volume() / all - 1.0).abs() < 1e-9);
    }

    /// Off a 35° hillside onto the flat it comes to rest. A block would gain `(0.7 − 0.2) cos² 35°` of its weight all the way down and lose 0.2 of it on the flat, so it goes 1.68
    /// times as far again there, 3.8 times its fall in all; the sheet, which also spreads, a little less. The other way round it does the same.
    #[test]
    fn it_comes_to_rest_as_far_out_as_its_friction_lets_it() {
        let hill = |x: f64| (30.0 - x).max(0.0) * 0.7;
        let run = |turn: bool| {
            let ground = |i: usize, j: usize| hill(0.5 * f64_of(if turn { j } else { i }));
            let count = if turn { [80, 240] } else { [240, 80] };
            let runs = Runs { turbulent: 1e9, ..Runs::DEBRIS };
            let mut flow = Debris::new(Meters::new(0.5), count, runs, ground);
            for a in 10..30 {
                for b in 30..50 {
                    let (i, j) = if turn { (b, a) } else { (a, b) };
                    flow.slides(i, j, Meters::new(1.0));
                }
            }
            let middle = |flow: &Debris| {
                let mut sum = [0.0; 3];
                for j in 0..count[1] {
                    for i in 0..count[0] {
                        let (h, along) = (flow.depth(i, j).value(), 0.5 * f64_of(if turn { j } else { i }));
                        let high = flow.ground(i, j).unwrap() + 0.5 * h;
                        sum = [sum[0] + h, sum[1] + h * along, sum[2] + h * high];
                    }
                }
                [sum[1] / sum[0], sum[2] / sum[0], sum[0]]
            };
            let from = middle(&flow);
            let mut time = 0.0;
            while (flow.runs() || time < 1.0) && time < 60.0 {
                flow.step(DT);
                time += DT.value();
            }
            let to = middle(&flow);
            println!("{time:.1} s, {:.1} m on for {:.1} m down", to[0] - from[0], from[1] - to[1]);
            assert!(time < 59.0 && (to[2] / from[2] - 1.0).abs() < 1e-9);
            (to[0] - from[0], from[1] - to[1])
        };
        let ((far, down), turned) = (run(false), run(true));
        assert!((far - turned.0).abs() < 1e-6);
        assert!((3.0..3.9).contains(&(far / down)), "{}", far / down);
    }
}
