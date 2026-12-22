//! A far diesel's smoke, off its own engine (`lod-systems.md` §2.1): its excess air and boost swept over its map's grid, its
//! law of soot tabled, and its boost's lag timed as its rack is thrown open.

use kn_engine::engine::{Engine, EngineSpec, Inputs};
use kn_engine::exhaust::soot_index;
use kn_engine::spec::Ignition;
use kn_lod_systems::{EngineMap, SmokeMap};
use kn_units::{RadiansPerSecond, Seconds};

use super::EngineSweep;

/// The dynamometer's step, s (the master clock's).
const DT: f64 = 1.0 / 240.0;
/// The soot's table: its step of excess air and how many, past which every engine burns lean.
const STEP: f64 = 0.02;
const STEPS: u32 = 100;
/// The rack its lag is timed from, and the longest a boost is waited for, s.
const IDLING: f64 = 0.2;
const WAITED: f64 = 20.0;

/// An engine held on the dynamometer.
struct Stand {
    engine: Engine,
    angle: f64,
}

impl Stand {
    /// It held `seconds` at speed `w` and `rack`: its mean brake torque, excess air and boost over the last `counted` of them.
    fn hold(&mut self, (w, rack): (f64, f64), (seconds, counted): (f64, f64)) -> [f64; 3] {
        let (mut t, mut sums, mut n) = (0.0, [0.0; 3], 0.0);
        while t < seconds {
            let out = self.engine.step(&Inputs::warm(self.angle, w, DT, rack));
            self.angle += w * DT;
            t += DT;
            if t > seconds - counted {
                let e = &self.engine;
                let read = [out.torque - out.damping * w, e.lambda, e.air.p_intake / AMBIENT];
                sums =
                    core::array::from_fn(|k| sums.get(k).copied().unwrap_or(0.0) + read.get(k).copied().unwrap_or(0.0));
                n += 1.0;
            }
        }
        sums.map(|s| s / f64::max(n, 1.0))
    }
}

/// The air it is swept in, Pa.
const AMBIENT: f64 = 101_325.0;

/// The smoke of the engine of `spec`, over the grid `sweep` gave its `map`. `None` for a spark engine, or where it cannot be
/// swept.
#[must_use]
pub fn engine_smoke(spec: &EngineSpec, sweep: &EngineSweep, map: &EngineMap) -> Option<SmokeMap> {
    if matches!(spec.fuel.ignition, Ignition::Spark { .. }) {
        return None;
    }
    let stand = || Some(Stand { engine: Engine::new(spec.clone(), 0.0, AMBIENT, 293.15, 363.15).ok()?, angle: 0.0 });
    let whole = |n: usize| u32::try_from(n).ok().map(f64::from);
    let (low, high) = (sweep.speeds.0.value(), sweep.speeds.1.value());
    let (mut lambda, mut boost) = (Vec::new(), Vec::new());
    for i in 0..sweep.at {
        let w = low + (high - low) * whole(i)? / whole(sweep.at - 1)?;
        let mut s = stand()?;
        let points: Option<Vec<[f64; 3]>> = (0..sweep.racks)
            .map(|j| {
                let rack = whole(j)? / whole(sweep.racks - 1)?;
                Some(s.hold((w, rack), (sweep.hold.0 + sweep.hold.1, sweep.hold.1)))
            })
            .collect();
        let points = points?;
        let most = map.most(RadiansPerSecond::new(w)).value();
        for j in 0..sweep.loads {
            let [l, b] = at(&points, most * whole(j)? / whole(sweep.loads - 1)?);
            lambda.push(l);
            boost.push(b);
        }
    }
    let table = (0..STEPS).map(|k| soot_index(f64::from(k) * STEP)).collect();
    let lag = lag(&mut stand()?, 0.5 * (low + high), sweep.hold.0)?;
    SmokeMap::new(map, [lambda, boost], (table, STEP), spec.injection.smoke_lambda, lag)
}

/// The excess air and boost at brake torque `t` on a rack sweep, between the settings either side of it.
fn at(points: &[[f64; 3]], t: f64) -> [f64; 2] {
    let mut before: Option<[f64; 3]> = None;
    for &[torque, l, b] in points {
        if torque >= t {
            return before.map_or([l, b], |[t0, l0, b0]| {
                let x = if torque > t0 { (t - t0) / (torque - t0) } else { 1.0 };
                [l0 + (l - l0) * x, b0 + (b - b0) * x]
            });
        }
        before = Some([torque, l, b]);
    }
    before.map_or([10.0, 1.0], |[_, l, b]| [l, b])
}

/// How long its boost takes to come `1 − 1/e` of the way at speed `w` as its rack is thrown open.
fn lag(stand: &mut Stand, w: f64, settle: f64) -> Option<Seconds> {
    let cycle = (4.0 * core::f64::consts::PI / w).max(DT);
    let [_, _, from] = stand.hold((w, IDLING), (settle, cycle));
    let (mut t, mut rose) = (0.0, Vec::new());
    while t < WAITED.min(3.0 * settle) {
        let [_, _, b] = stand.hold((w, 1.0), (cycle, cycle));
        t += cycle;
        rose.push((t, b));
    }
    let to = rose.last()?.1;
    let mark = from + (to - from) * (1.0 - core::f64::consts::E.recip());
    let at = rose.iter().find(|(_, b)| *b >= mark).map_or(cycle, |(t, _)| *t);
    Some(Seconds::new(at.max(cycle)))
}
