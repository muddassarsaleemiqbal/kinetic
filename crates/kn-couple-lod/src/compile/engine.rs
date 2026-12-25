//! An engine's quasi-steady map (`lod-systems.md` §2.1): its own event-resolved model run on a dynamometer at each
//! speed of a grid from idle to the top, its rack stepped from shut to full and held at each until its turbocharger
//! has settled, its mean brake torque and fuel flow measured there. Each speed's most torque is its full-rack torque,
//! and its fuel flow at even shares of that torque is read off the rack sweep, on the curve through its settings, so a
//! player's bore, stroke, turbocharger or clogged filter gives the far engine exactly what it gives the near one.
//! Its most torque is taken in thin air too, so that a far truck on a pass and a far aircraft lose what the near one does.

use kn_engine::engine::{Engine, EngineSpec, Inputs};
use kn_lod_systems::EngineMap;
use kn_units::{KilogramsPerCubicMeter, KilogramsPerSecond, NewtonMeters, RadiansPerSecond, Seconds};

/// The dynamometer's step, s (the master clock's).
const DT: f64 = 1.0 / 240.0;
/// The rack its governor turns a cycle for a torque that misses by the whole.
const GAIN: f64 = 0.1;
/// The same for one that has run before and only has to follow its car, and the share it may miss by.
const HASTE: f64 = 0.2;
const NEAR: f64 = 0.05;
/// The least torque its governor takes a miss as a share of, N·m.
const LEAST: f64 = 100.0;

/// The air it is swept in, Pa and K: a warm day at sea level.
const SEA: (f64, f64) = (101_325.0, 293.15);
/// The thin air its most torque is swept in too, the standard atmosphere's at 3,000 m (ISO 2533).
const THIN: (f64, f64) = (70_121.0, 268.66);
/// Dry air's gas constant, J/(kg·K) (ISO 2533).
const R_DRY: f64 = 287.053;

/// Torques nearer than this are one, N·m.
const SAME: f64 = 1e-3;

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
    let (mut speeds, mut most, mut fuel, mut aloft) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for i in 0..sweep.at {
        let w = low + (high - low) * share(i, sweep.at)?;
        let (points, run) = rack_sweep(spec, w, sweep)?;
        let top = points.iter().map(|p| p.0).fold(f64::MIN, f64::max).max(0.0);
        speeds.push(RadiansPerSecond::new(w));
        most.push(NewtonMeters::new(top));
        aloft.push(NewtonMeters::new(up_there(run, w, sweep.hold, THIN).max(0.0)));
        for j in 0..sweep.loads {
            fuel.push(KilogramsPerSecond::new(fuel_at(&points, top * share(j, sweep.loads)?)));
        }
    }
    let density = |(p, t): (f64, f64)| KilogramsPerCubicMeter::new(p / (R_DRY * t));
    EngineMap::new(&speeds, &most, sweep.loads, &fuel)?.breathing((density(SEA), density(THIN)), &aloft)
}

/// The mean brake torque at full rack of `run`, which runs so at sea level, once it has been brought up into `air` and its
/// turbocharger has settled there, N·m. An engine started cold of boost up there might not light its fuel at all.
fn up_there(mut run: Running, w: f64, hold: (f64, f64), air: (f64, f64)) -> f64 {
    let cycles = |s: f64| libm::ceil(s.max(cycle(w)) / cycle(w));
    run.air = air;
    let _ = run.hold(w, cycles(hold.0));
    run.hold(w, cycles(hold.1)).0
}

/// The mean brake torque of the engine of `spec` at full rack at speed `w` in `air`, N·m.
#[cfg(test)]
pub(super) fn full_rack(spec: &EngineSpec, w: f64, sweep: &EngineSweep, air: (f64, f64)) -> Option<f64> {
    Some(up_there(rack_sweep(spec, w, sweep)?.1, w, sweep.hold, air))
}

/// The mean brake torque (N·m) and fuel flow (kg/s) at each rack setting, shut to full, at speed `w`, and the engine as it
/// runs at the last.
fn rack_sweep(spec: &EngineSpec, w: f64, sweep: &EngineSweep) -> Option<(Vec<(f64, f64)>, Running)> {
    let mut run = Running::new(spec, SEA)?;
    // Whole cycles, so that no half of one is measured.
    let cycles = |s: f64| libm::ceil(s / cycle(w));
    let mut points = Vec::with_capacity(sweep.racks);
    for j in 0..sweep.racks {
        let rack = f64::from(u32::try_from(j).ok()?) / f64::from(u32::try_from(sweep.racks - 1).ok()?);
        run.rack = rack;
        let (torque, fuel) = run.hold(w, cycles(sweep.hold.0));
        let (torque, fuel) = if sweep.hold.1 > 0.0 { run.hold(w, cycles(sweep.hold.1)) } else { (torque, fuel) };
        points.push((torque, fuel));
    }
    Some((points, run))
}

/// How long a four-stroke's cycle takes at `w` rad/s, two crank turns, s.
fn cycle(w: f64) -> f64 {
    (4.0 * core::f64::consts::PI / w).max(DT)
}

/// The fuel flow at brake torque `t` on a rack sweep, on the monotone cubic through its settings (held at the ends): an
/// engine burns more for each further N·m the harder it works, and a chord reads up to 2 % too much between two settings.
/// Fritsch and Carlson, *SIAM J. Numer. Anal.* 17(2), 1980, with the slopes of Fritsch and Butland, *SIAM J. Sci. Stat.
/// Comput.* 5(2), 1984.
fn fuel_at(points: &[(f64, f64)], t: f64) -> f64 {
    let mut sorted: Vec<(f64, f64)> = points.to_vec();
    sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Two settings that give the same torque, past where the smoke limit holds the fuel, are one.
    sorted.dedup_by(|a, b| a.0 - b.0 < SAME);
    let k = sorted.partition_point(|p| p.0 <= t);
    let at = |i: usize| sorted.get(i).copied();
    let secant = |a: (f64, f64), b: (f64, f64)| (b.0 - a.0, (b.1 - a.1) / (b.0 - a.0));
    // The slope at `b` between its neighbours; at an end, its one secant.
    let slope = |a: Option<(f64, f64)>, b: (f64, f64), c: Option<(f64, f64)>| match (a, c) {
        (Some(a), Some(c)) => {
            let ((h0, d0), (h1, d1)) = (secant(a, b), secant(b, c));
            if d0 * d1 > 0.0 { 3.0 * (h0 + h1) / ((2.0 * h1 + h0) / d0 + (h1 + 2.0 * h0) / d1) } else { 0.0 }
        }
        (Some(a), None) => secant(a, b).1,
        (None, Some(c)) => secant(b, c).1,
        (None, None) => 0.0,
    };
    match (k.checked_sub(1).and_then(at), at(k)) {
        (Some(a), Some(b)) => {
            let (h, _) = secant(a, b);
            let before = k.checked_sub(2).and_then(at);
            let (ma, mb) = (slope(before, a, Some(b)), slope(Some(a), b, at(k + 1)));
            let u = (t - a.0) / h;
            let v = 1.0 - u;
            v * v * (1.0 + 2.0 * u) * a.1 + u * u * (1.0 + 2.0 * v) * b.1 + h * u * v * (v * ma - u * mb)
        }
        (Some((_, f)), None) | (None, Some((_, f))) => f,
        (None, None) => 0.0,
    }
}

/// An engine as it runs warm at a steady speed under a steady load, for a vehicle that comes near: its turbocharger spun
/// up, its walls soaked, its cylinders part way through their cycles.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Running {
    /// The engine.
    pub engine: Engine,
    /// Its crank's angle, rad.
    pub angle: f64,
    /// Its rack, 0 to 1.
    pub rack: f64,
    /// The share of its fuel's heat that its coolant takes.
    pub to_coolant: f64,
    /// What its cylinders give its walls, W.
    walls: f64,
    /// The air it breathes, Pa and K.
    air: (f64, f64),
}

/// The engine of `spec` run up at `speed` until it gives `torque` steadily, over `settle` seconds
/// ([`Running::brought`]). `None` if it cannot be built, or gives less than that at its full rack.
#[must_use]
pub fn engine_at(spec: &EngineSpec, speed: RadiansPerSecond, torque: NewtonMeters, settle: Seconds) -> Option<Running> {
    let mut run = Running::new(spec, SEA)?;
    run.rack = 0.5;
    let gave = run.brought(speed, torque, settle);
    (gave.value() > torque.value() - 0.1 * torque.value().abs().max(LEAST)).then_some(run)
}

impl Running {
    /// The engine of `spec` warm in `air` (Pa, K), its rack shut. `None` if it cannot be built.
    fn new(spec: &EngineSpec, air: (f64, f64)) -> Option<Self> {
        let engine = Engine::new(spec.clone(), 0.0, air.0, air.1, 363.15).ok()?;
        Some(Self { engine, angle: 0.0, rack: 0.0, to_coolant: 0.0, walls: 0.0, air })
    }

    /// Runs it on a dynamometer at `w` rad/s with its rack where it is for `cycles` cycles (at least one), its walls kept
    /// as warm as long running so would have them: they take a minute or so to get there, and burn more until they have.
    /// Its mean brake torque, N·m, and fuel flow, kg/s, over them.
    pub(super) fn hold(&mut self, w: f64, cycles: f64) -> (f64, f64) {
        let warm = Inputs::warm(0.0, w, DT, 0.0);
        let (fuel, from) = (self.engine.books.fuel, self.angle);
        let (mut torque, mut done, mut all) = (0.0, 0.0, 0.0);
        while done < cycles.max(1.0) {
            let (chemical, gave, mut heat) = (self.engine.books.chemical, self.engine.books.wall, 0.0);
            let mut n = 0.0;
            // To the step past the cycle's end, so that over many the fraction over is one step's, not one in each.
            while n < 1.0 || self.angle - from < (done + 1.0) * w * cycle(w) {
                let (p_ambient, t_ambient) = self.air;
                let warm = Inputs::warm(self.angle, w, DT, self.rack);
                let out = self.engine.step(&Inputs { p_ambient, t_ambient, ..warm });
                self.angle += w * DT;
                torque += out.torque - out.damping * w;
                heat += out.q_coolant * DT;
                n += 1.0;
            }
            let burnt = self.engine.books.chemical - chemical;
            if burnt > 0.0 {
                self.to_coolant += (heat / burnt - self.to_coolant) * 0.1;
            }
            self.walls += ((self.engine.books.wall - gave) / (n * DT) - self.walls) * 0.1;
            self.engine.soak(self.walls, (warm.t_coolant, warm.t_oil));
            done += 1.0;
            all += n;
        }
        (torque / all, (self.engine.books.fuel - fuel) / (all * DT))
    }

    /// Runs it on a dynamometer at `speed` until it gives `torque` steadily, over `settle` seconds, its rack turned by a
    /// governor on what the mean torque misses, its walls kept as warm as long running at that load would have them (they
    /// take a minute or so to get there). The mean torque it gives by then: less where its turbocharger still lags.
    pub fn brought(&mut self, speed: RadiansPerSecond, torque: NewtonMeters, settle: Seconds) -> NewtonMeters {
        self.governed((speed, torque), settle, (GAIN, 0.0))
    }

    /// One that has run before, run on to `speed` and `torque` for at most `settle` seconds, as [`Running::brought`] does
    /// but only until a cycle's mean is near enough: whoever drives it trims the rest.
    pub fn taken_up(&mut self, speed: RadiansPerSecond, torque: NewtonMeters, settle: Seconds) -> NewtonMeters {
        self.governed((speed, torque), settle, (HASTE, NEAR))
    }

    /// Runs it at a speed for a torque over `settle` seconds, its rack turned by `gain`, or until a cycle whose mean misses
    /// by less than the share `near`. That cycle's mean torque.
    fn governed(
        &mut self,
        (speed, torque): (RadiansPerSecond, NewtonMeters),
        settle: Seconds,
        (gain, near): (f64, f64),
    ) -> NewtonMeters {
        let (w, want) = (speed.value(), torque.value());
        let (mut mean, mut spent) = (0.0, 0.0);
        while spent < settle.value() {
            (mean, _) = self.hold(w, 1.0);
            let miss = (want - mean) / want.abs().max(LEAST);
            if miss.abs() < near {
                break;
            }
            self.rack = kn_math::det::clamp(self.rack + gain * miss, 0.0, 1.0);
            spent += libm::ceil(cycle(w) / DT) * DT;
        }
        NewtonMeters::new(mean)
    }
}
