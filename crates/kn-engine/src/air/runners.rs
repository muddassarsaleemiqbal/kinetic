//! Intake runners tuned by their length, and cams that move (`machines-engines.md` §2.2, item 3): how much of its swept volume a
//! cylinder fills at each speed, from its pipe, its valves and when they open and shut.
//!
//! The air in a runner is a plug, `ρ A l`, on a spring, the gas in the cylinder. The piston pulls it into motion, and at the end of
//! the stroke it runs on and packs the cylinder over the manifold's pressure, most at the speed where its swing fits the time
//! the valve is open (Heywood 2018, §6.2; Engelman's Helmholtz resonator, whose formula the tests hold it to). A valve that
//! shuts later keeps more of that at speed and gives charge back to the pipe when the engine is slow; one that opens earlier lets
//! exhaust into the pipe when it is slow.
//!
//! One intake stroke is worked out at each speed, runner and cam position when the engine is built ([`trace::filling`]), and the
//! engine reads the [`Map`]. The pipe's own waves up and down its length while the valve is shut, and what one cylinder's pull does
//! to the next one's, are left out.

use core::f64::consts::PI;

use crate::spec::Geometry;

mod trace;
pub use trace::filling;

/// A degree.
const DEG: f64 = PI / 180.0;
/// Speeds and cam positions the map holds.
const SPEEDS: usize = 41;
const TURNS: usize = 4;

/// The pipe from the plenum to one cylinder's inlet valves.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Runner {
    /// Its bore, m, the cylinder head's port with it.
    pub bore: f64,
    /// Its length, m: the long way, and the short way past a flap; equal for a plain pipe.
    pub length: [f64; 2],
}

/// The inlet valves, and the exhaust's as they shut.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Valves {
    /// How many inlet valves a cylinder has, one's head across, m, and its lift, m.
    pub inlet: (f64, f64, f64),
    /// When the inlet opens, rad before the piston's top, and shuts, rad after its bottom, its cam at rest.
    pub open: [f64; 2],
    /// The exhaust valves, likewise.
    pub exhaust: (f64, f64, f64),
    /// When they shut, rad after the top, and for how long they were open, rad.
    pub shut: [f64; 2],
}

impl Valves {
    /// Four valves in a cylinder of `bore`: the inlets 0.38 of it across and the exhausts 0.32, lifted a quarter of that
    /// (Heywood 2018, §6.3: 0.35 to 0.37 and 0.28 to 0.32), opening 10° before the top and shutting 50° after the bottom.
    #[must_use]
    pub fn four(bore: f64) -> Self {
        Self {
            inlet: (2.0, 0.37 * bore, 0.092 * bore),
            open: [10.0 * DEG, 50.0 * DEG],
            exhaust: (2.0, 0.31 * bore, 0.085 * bore),
            shut: [10.0 * DEG, 230.0 * DEG],
        }
    }

    /// How long the inlet is open, rad.
    #[must_use]
    pub fn inlet_angle(&self) -> f64 {
        let [opens, shuts] = self.open;
        PI + opens + shuts
    }
}

/// What turns the inlet's cam against its drive: a vane in oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Phaser {
    /// How far it can bring the inlet forward, rad of crank.
    pub range: f64,
    /// How fast on full oil pressure, rad of crank a second.
    pub rate: f64,
    /// The gauge pressure under which its spring puts it back on its stop, Pa.
    pub least: f64,
}

impl Phaser {
    /// A common one: 40° of crank, 150° a second, 1 bar (estimates).
    #[must_use]
    pub const fn vane() -> Self {
        Self { range: 40.0 * DEG, rate: 150.0 * DEG, least: 1e5 }
    }
}

/// An engine's tuned intake.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tuning {
    /// Its runners.
    pub runner: Runner,
    /// Its valves.
    pub valves: Valves,
    /// What moves its inlet cam, if it can be moved.
    pub phaser: Option<Phaser>,
}

/// The time the flap between a runner's two lengths takes over, s.
const FLAP: f64 = 0.15;

/// How full a cylinder gets, over its swept volume at the manifold's density: by runner, cam position and speed.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Map {
    /// The fastest speed it holds, rad/s.
    fastest: f64,
    /// `[long, short]`, then each cam position from rest to right forward, then each speed from nought.
    fill: [Vec<Vec<f64>>; 2],
    /// The setting that fills it most at each speed.
    best: Vec<Set>,
}

/// Where an engine's cam and flap stand.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Set {
    /// How far forward the cam is, a share of its range.
    pub cam: f64,
    /// How far the flap has opened the short way, 0 to 1.
    pub short: f64,
}

fn ratio(k: usize, n: usize) -> f64 {
    let f = |i: usize| f64::from(u32::try_from(i).unwrap_or(0));
    f(k) / f(n).max(1.0)
}

impl Map {
    /// The map of `tuning` on `geometry` up to `fastest` rad/s.
    #[must_use]
    pub fn new(geometry: &Geometry, tuning: &Tuning, fastest: f64) -> Self {
        let turns = if tuning.phaser.is_some() { TURNS } else { 1 };
        let range = tuning.phaser.map_or(0.0, |p| p.range);
        let fill = tuning.runner.length.map(|length| {
            (0..turns)
                .map(|t| {
                    let cam = range * ratio(t, TURNS - 1);
                    (0..SPEEDS)
                        .map(|k| filling(geometry, tuning, (length, cam), fastest * ratio(k, SPEEDS - 1)))
                        .collect()
                })
                .collect()
        });
        let mut map = Self { fastest, fill, best: Vec::new() };
        map.best = (0..SPEEDS).map(|k| map.fullest(turns, fastest * ratio(k, SPEEDS - 1))).collect();
        map
    }

    /// How full a cylinder gets at `omega` with the intake `set` so.
    #[must_use]
    pub fn at(&self, omega: f64, set: Set) -> f64 {
        let [long, short] = &self.fill;
        let on = |table: &Vec<Vec<f64>>| {
            between(table.len(), set.cam, |t| {
                table.get(t).map_or(1.0, |row| {
                    between(row.len(), omega.abs() / self.fastest.max(1.0), |k| row.get(k).copied().unwrap_or(1.0))
                })
            })
        };
        let (a, b) = (on(long), on(short));
        a + (b - a) * set.short.clamp(0.0, 1.0)
    }

    /// The setting that fills it most at `omega`.
    #[must_use]
    pub fn best(&self, omega: f64) -> Set {
        let share = omega.abs() / self.fastest.max(1.0);
        let of = |f: fn(&Set) -> f64| between(self.best.len(), share, |k| self.best.get(k).map_or(0.0, f));
        // The cam goes anywhere in its range; the flap stands open or shut.
        Set { cam: of(|s| s.cam), short: if of(|s| s.short) > 0.5 { 1.0 } else { 0.0 } }
    }

    /// The same looked for among the `turns` cam positions and both runners.
    fn fullest(&self, turns: usize, omega: f64) -> Set {
        let mut best = (f64::NEG_INFINITY, Set::default());
        for short in [0.0, 1.0] {
            for t in 0..turns {
                let set = Set { cam: ratio(t, turns - 1), short };
                let fill = self.at(omega, set);
                if fill > best.0 + 1e-9 {
                    best = (fill, set);
                }
            }
        }
        best.1
    }
}

/// The value at `share` of the way along `n` evenly spaced ones.
fn between(n: usize, share: f64, value: impl Fn(usize) -> f64) -> f64 {
    let mut left = share.clamp(0.0, 1.0) * ratio(n.saturating_sub(1), 1);
    let mut k = 0;
    while left > 1.0 && k + 2 < n {
        left -= 1.0;
        k += 1;
    }
    let (a, b) = (value(k), value((k + 1).min(n.saturating_sub(1))));
    a + (b - a) * left.min(1.0)
}

impl Tuning {
    /// Moves the cam and the flap over `dt` toward `want`, on oil at `pressure` over the ambient, Pa. With too little of it
    /// the cam falls back on its stop.
    #[must_use]
    pub fn moved(&self, set: Set, want: Set, pressure: f64, dt: f64) -> Set {
        let short = set.short + (want.short - set.short) * dt / (FLAP + dt);
        let cam = self.phaser.map_or(0.0, |p| {
            let goal = if pressure > p.least { want.cam } else { 0.0 };
            let most = p.rate / p.range * dt;
            set.cam + (goal - set.cam).clamp(-most, most)
        });
        Set { cam, short }
    }
}

#[cfg(test)]
mod tests;
