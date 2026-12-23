//! Bench 4's disc mower (`docs/catalogue/coverage-machines.md`, the rotary disc mower of 3.2 m; `docs/decisions.md` §1016): the PTO station's 4.5 L diesel drives a tractor through a field
//! of grass and eight discs through it at 3,000 rpm.
//!
//! - **Its driveline**: crank → the PTO's wet clutch and its gear, 2,000 to 1,000 rpm, or to 540 where somebody has fitted the wrong stub → a slip clutch set at 900 N·m → an overrunning
//!   clutch, so that the discs run on when the PTO stops → the bar's gears, three to one up to its discs.
//! - **Its bar** is [`kn_terrain_tool::Cutterbar`]: what it leaves standing, what it takes and what stones do to it.
//! - **The tractor** goes in one of five gears off the same crank, so an engine that lugs slows both and the knives' bite stays what it was.
//! - **The field** is a strip as wide as the bar in rows of 0.1 m, each remembering what each disc left of it.

use core::f64::consts::PI;

use kn_drivetrain::clutch::{Freewheel, SlipClutch, SlipClutchSpec};
use kn_drivetrain::pto::TractorPto;
use kn_drivetrain::{Handle, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
pub use kn_terrain_tool::Struck;
use kn_terrain_tool::{Cutterbar, CutterbarSpec, Sward};
use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, RadiansPerSecond, Seconds};

use super::pto::{AT_540, NO_LOAD, pack, slip_clutch};
use super::specs::four_five;
use super::stand::Stand;

const DT: f64 = 1.0 / 240.0;
/// Its gears, km/h at 2,000 rpm.
pub const GEARS: [f64; 5] = [6.0, 9.0, 12.0, 16.0, 20.0];
/// What it takes to push the tractor and drag the mower's skids, N (6 t on grass at 0.07, and a quarter of 700 kg), and its gears' share.
const DRAG: f64 = 5_800.0;
const GEARED: f64 = 0.85;
/// The bar's gears' step up from its input to its discs.
const STEP_UP: f64 = 3.0;
/// The discs, their gears and hubs on the bar's input, kg·m²: 0.25 each (an **estimate**) by the square of the step.
const DISCS: f64 = 8.0 * 0.25 * STEP_UP * STEP_UP;
/// What the slip clutch is set at, N·m, and the PTO's soft start, s.
const SETTING: f64 = 900.0;
const SOFT: f64 = 6.0;
/// A row of the field, m, and how many it remembers.
pub const ROW: f64 = 0.1;
const ROWS: usize = 400;
/// How far ahead of the bar a stone is laid, m.
const AHEAD: f64 = 3.0;
/// Its engine's torque filter, s.
const SMOOTH: f64 = 0.25;

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MowingReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, rpm, and torque, N·m.
    pub engine: (f64, f64),
    /// Whether the PTO is engaged, and whether its clutch has locked.
    pub pto: (bool, bool),
    /// Whether the slip clutch slips, and how hot it is, °C.
    pub slip: (bool, f64),
    /// The discs' speed, rpm, and their knives', m/s.
    pub discs: (f64, f64),
    /// How fast it goes, km/h.
    pub ahead: f64,
    /// What its discs churn, cut and throw with, kW.
    pub takes: [f64; 3],
    /// The share it has left standing over the last 5 m.
    pub left: f64,
    /// What it has mown, m², and laid in its swath, kg.
    pub mown: (f64, f64),
    /// How hard it shakes, kN.
    pub shakes: f64,
    /// The last stone's doing, and to which disc.
    pub struck: Option<(usize, Struck)>,
}

/// A stone in the way: where along the strip, before which disc and how big, m.
#[derive(Clone, Copy, Debug)]
struct Stone {
    at: f64,
    disc: usize,
    across: Meters,
}

/// The tractor and its mower.
pub struct Mowing {
    stand: Stand,
    engine: Engine,
    crank: Shaft,
    input: Shaft,
    pto: Handle<TractorPto>,
    slip: Handle<SlipClutch>,
    bar: Cutterbar,
    sward: Sward,
    gear: usize,
    gone: f64,
    /// The rows it has been over, the newest last, each with the share each disc left of it.
    rows: Vec<Vec<f64>>,
    stones: Vec<Stone>,
    laid: usize,
    slow: bool,
    turned: f64,
    torque: f64,
    reading: MowingReading,
}

impl Mowing {
    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The tractor before a first cut of grass, its engine at 2,000 rpm and its PTO off, on the 1,000 rpm stub or, `slow`, on the 540 one. None if a part cannot be built.
    #[must_use]
    pub fn new(slow: bool) -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let governor = Governor::placed(NO_LOAD * AT_540, 0.075, 3.0, 600.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let crank = stand.shaft(3.0, 1.05 * AT_540)?;
        let (stub, line, input) = (stand.shaft(0.05, 0.0)?, stand.shaft(0.05, 0.0)?, stand.shaft(DISCS, 0.0)?);
        let pto = TractorPto::new(
            &mut stand.line,
            (crank, stub),
            if slow { 2000.0 / 540.0 } else { 2.0 },
            (pack(8.0), NewtonMeters::new(900.0)),
            (pack(6.0), NewtonMeters::new(1000.0)),
            Seconds::new(SOFT),
        );
        let pto = stand.line.add(pto);
        let spec = SlipClutchSpec { setting: NewtonMeters::new(SETTING), ..slip_clutch() };
        let slip = SlipClutch::new(&mut stand.line, (stub, line), spec, Kelvin::from_celsius(20.0)?);
        let slip = stand.line.add(slip);
        let free = Freewheel::new(&mut stand.line, line, Some(input));
        stand.line.add(free);
        Some(Self {
            stand,
            engine,
            crank,
            input,
            pto,
            slip,
            bar: Cutterbar::new(CutterbarSpec::standard()),
            sward: Sward::FIRST_CUT,
            gear: 0,
            gone: 0.0,
            rows: Vec::new(),
            stones: Vec::new(),
            laid: 0,
            slow,
            turned: 0.0,
            torque: 0.0,
            reading: MowingReading::default(),
        })
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> MowingReading {
        self.reading
    }

    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// Its bar, to read.
    #[must_use]
    pub const fn bar(&self) -> &Cutterbar {
        &self.bar
    }

    /// The angle its discs have turned by, rad.
    #[must_use]
    pub const fn turned(&self) -> f64 {
        self.turned
    }

    /// How far it has gone, m, and the rows behind it, the newest last, each with the share each disc left of it.
    #[must_use]
    pub fn field(&self) -> (f64, &[Vec<f64>]) {
        (self.gone, &self.rows)
    }

    /// The stones ahead of the bar: how far, before which disc, and how big, m.
    pub fn stones(&self) -> impl Iterator<Item = (f64, usize, f64)> + '_ {
        self.stones.iter().map(|s| (s.at - self.gone, s.disc, s.across.value()))
    }

    /// Engages the PTO or, engaged, disengages it.
    pub fn toggle(&mut self) {
        if let Some(p) = self.stand.line.get_mut(self.pto) {
            if p.engaged() { p.disengage() } else { p.engage() }
        }
    }

    /// Its gear: 0 stands still, and 1 to 5 are [`GEARS`].
    #[must_use]
    pub const fn gear(&self) -> usize {
        self.gear
    }

    /// Puts it in `gear`.
    pub fn shift(&mut self, gear: usize) {
        self.gear = gear.min(GEARS.len());
    }

    /// How many stones have been laid.
    #[must_use]
    pub const fn laid(&self) -> usize {
        self.laid
    }

    /// Whether it is on the 540 rpm stub.
    #[must_use]
    pub const fn slow(&self) -> bool {
        self.slow
    }

    /// Lays a stone `across` 3 m ahead of disc `disc`.
    pub fn lay(&mut self, disc: usize, across: Meters) {
        self.laid += 1;
        self.stones.push(Stone { at: self.gone + AHEAD, disc, across });
    }

    /// Fits new knives, and hubs where they have sheared.
    pub fn mend(&mut self) {
        self.bar.mend();
        self.reading.struck = None;
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, omega) = self.stand.motion(self.crank);
        let out = self.engine.step(&Inputs::warm(theta, omega, DT, 1.0));
        // Metres gone for each radian of the crank, in gear.
        let along = self.gear.checked_sub(1).and_then(|g| GEARS.get(g)).map_or(0.0, |g| g / 3.6 / AT_540);
        self.stand.line.apply(self.crank, out.torque - DRAG * along / GEARED, out.damping);
        let ahead = MetersPerSecond::new((along * omega).max(0.0));
        let turning = self.stand.motion(self.input).1;
        let turns = RadiansPerSecond::new(STEP_UP * turning);
        let takes = self.bar.takes(&self.sward, ahead, turns).map(|w| w.value());
        let load: f64 = takes.iter().sum();
        self.stand.line.apply(self.input, 0.0, load / (turning * turning).max(1.0));
        self.stand.step();
        self.turned += turns.value() * DT;
        self.torque += (out.torque - out.damping * omega - self.torque) * DT / SMOOTH;
        self.mow(ahead, turns);
        self.read(ahead, turns, takes);
    }

    /// Goes over the next bit of the field, and what lies in it.
    fn mow(&mut self, ahead: MetersPerSecond, turns: RadiansPerSecond) {
        let on = ahead.value() * DT;
        let from = self.gone;
        self.gone += on;
        let leaves: Vec<f64> = (0..self.bar.discs().len()).map(|n| self.bar.leaves(n, ahead, turns)).collect();
        // A step that ends in another row than it began in cuts a part of both.
        let edge = ROW * (self.gone / ROW).floor();
        let within = self.gone - edge.max(from);
        let turns_over = self.rows.is_empty() || edge > from;
        self.cut(on - within, &leaves);
        if turns_over {
            self.rows.push(vec![1.0; leaves.len()]);
            if self.rows.len() > ROWS {
                self.rows.remove(0);
            }
        }
        self.cut(within, &leaves);
        let gone: f64 = leaves.iter().map(|left| (1.0 - left) * on * self.bar.spec().pitch.value()).sum();
        self.reading.mown.0 += gone;
        self.reading.mown.1 += gone * self.sward.mass.value();
        self.bar.wear(gone / 8.0);
        let (met, ahead): (Vec<Stone>, Vec<Stone>) = self.stones.iter().partition(|s| s.at <= self.gone);
        self.stones = ahead;
        for stone in met {
            if let Some(struck) = self.bar.strike(stone.disc, stone.across, turns) {
                self.reading.struck = Some((stone.disc, struck));
            }
        }
    }

    /// Takes from the row under the bar what `on` more metres cut of it.
    fn cut(&mut self, on: f64, leaves: &[f64]) {
        if let Some(row) = self.rows.last_mut() {
            for (stands, left) in row.iter_mut().zip(leaves) {
                *stands = (*stands - (1.0 - left) * on / ROW).max(0.0);
            }
        }
    }

    fn read(&mut self, ahead: MetersPerSecond, turns: RadiansPerSecond, takes: [f64; 3]) {
        let pto = self.stand.line.get(self.pto);
        let slip = self.stand.line.get(self.slip);
        // The row under the bar is still being cut.
        let behind = self.rows.len().saturating_sub(1);
        let last = self.rows.get(behind.saturating_sub(50)..behind).unwrap_or_default();
        let (sum, count) = last.iter().flatten().fold((0.0, 0.0), |(s, n), left| (s + left, n + 1.0));
        self.reading = MowingReading {
            time: self.reading.time + DT,
            engine: (self.stand.motion(self.crank).1 * 30.0 / PI, self.torque),
            pto: (pto.is_some_and(TractorPto::engaged), pto.is_some_and(|p| p.clutch().plates().sticking())),
            slip: slip.map_or((false, 20.0), |c| (c.slipping(), c.temperature().to_celsius())),
            discs: (turns.value() * 30.0 / PI, self.bar.spec().tips(turns).value()),
            ahead: 3.6 * ahead.value(),
            takes: takes.map(|w| 1e-3 * w),
            left: if count > 0.0 { sum / count } else { 1.0 },
            shakes: 1e-3 * self.bar.shakes(turns).value(),
            ..self.reading
        };
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
