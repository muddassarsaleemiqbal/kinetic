//! An engine's quasi-steady map (`lod-systems.md` §2.1): its own event-resolved model run on a dynamometer at each
//! speed of a grid from idle to the top, its rack stepped from shut to full and held at each until its turbocharger
//! has settled, its mean brake torque and fuel flow measured there. Each speed's most torque is its full-rack torque,
//! and its fuel flow at even shares of that torque is read off the rack sweep between the points either side, so a
//! player's bore, stroke, turbocharger or clogged filter gives the far engine exactly what it gives the near one.

use kn_engine::engine::{Engine, EngineSpec, Inputs};
use kn_lod_systems::EngineMap;
use kn_units::{KilogramsPerSecond, NewtonMeters, RadiansPerSecond};

/// The dynamometer's step, s (the master clock's).
const DT: f64 = 1.0 / 240.0;

/// How an engine is swept.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineSweep {
    /// The lowest and highest speeds, rad/s.
    pub speeds: (RadiansPerSecond, RadiansPerSecond),
    /// Speeds in the grid (at least two).
    pub at: usize,
    /// Rack settings swept, shut to full (at least two).
    pub racks: usize,
    /// Even shares of the most torque the map keeps (at least two).
    pub loads: usize,
    /// Seconds each rack setting is held before it is measured, and measured.
    pub hold: (f64, f64),
}

/// The engine of `spec` swept as `sweep` says, warm at sea level. `None` if the engine cannot be built or the sweep
/// is too small.
#[must_use]
pub fn engine_map(spec: &EngineSpec, sweep: &EngineSweep) -> Option<EngineMap> {
    if sweep.at < 2 || sweep.racks < 2 || sweep.loads < 2 {
        return None;
    }
    let (low, high) = (sweep.speeds.0.value(), sweep.speeds.1.value());
    let share = |k: usize, n: usize| Some(f64::from(u32::try_from(k).ok()?) / f64::from(u32::try_from(n - 1).ok()?));
    let (mut speeds, mut most, mut fuel) = (Vec::new(), Vec::new(), Vec::new());
    for i in 0..sweep.at {
        let w = low + (high - low) * share(i, sweep.at)?;
        let points = rack_sweep(spec, w, sweep)?;
        let top = points.iter().map(|p| p.0).fold(f64::MIN, f64::max).max(0.0);
        speeds.push(RadiansPerSecond::new(w));
        most.push(NewtonMeters::new(top));
        for j in 0..sweep.loads {
            fuel.push(KilogramsPerSecond::new(fuel_at(&points, top * share(j, sweep.loads)?)));
        }
    }
    EngineMap::new(&speeds, &most, sweep.loads, &fuel)
}

/// The mean brake torque (N·m) and fuel flow (kg/s) at each rack setting, shut to full, at speed `w`.
fn rack_sweep(spec: &EngineSpec, w: f64, sweep: &EngineSweep) -> Option<Vec<(f64, f64)>> {
    let mut e = Engine::new(spec.clone(), 0.0, 101_325.0, 293.15, 363.15).ok()?;
    let mut theta = 0.0;
    let steps = |s: f64| libm::ceil(s / DT).max(1.0);
    let mut points = Vec::with_capacity(sweep.racks);
    for j in 0..sweep.racks {
        let rack = f64::from(u32::try_from(j).ok()?) / f64::from(u32::try_from(sweep.racks - 1).ok()?);
        hold(&mut e, (&mut theta, w, rack), steps(sweep.hold.0));
        let fuel0 = e.books.fuel;
        let torque = hold(&mut e, (&mut theta, w, rack), steps(sweep.hold.1));
        points.push((torque, (e.books.fuel - fuel0) / sweep.hold.1.max(DT)));
    }
    Some(points)
}

/// Runs `e` at speed `w` with the rack at `rack` for `steps` steps from crank angle `theta`; its mean brake torque.
fn hold(e: &mut Engine, (theta, w, rack): (&mut f64, f64, f64), steps: f64) -> f64 {
    let (mut torque, mut n) = (0.0, 0.0);
    while n < steps {
        let out = e.step(&Inputs::warm(*theta, w, DT, rack));
        *theta += w * DT;
        torque += out.torque - out.damping * w;
        n += 1.0;
    }
    torque / f64::max(n, 1.0)
}

/// The fuel flow at brake torque `t` on a rack sweep, between the settings either side of it (held at the ends).
fn fuel_at(points: &[(f64, f64)], t: f64) -> f64 {
    let mut sorted: Vec<(f64, f64)> = points.to_vec();
    sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
    let k = sorted.partition_point(|p| p.0 <= t);
    match (k.checked_sub(1).and_then(|i| sorted.get(i)), sorted.get(k)) {
        (Some(&(t0, f0)), Some(&(t1, f1))) if t1 > t0 => f0 + (f1 - f0) * (t - t0) / (t1 - t0),
        (Some(&(_, f)), _) | (None, Some(&(_, f))) => f,
        (None, None) => 0.0,
    }
}
