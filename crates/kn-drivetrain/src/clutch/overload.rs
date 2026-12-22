//! The overload clutches an implement's drive has in place of a shear bolt (`torque_limiter`, `machines-drivetrain.md`
//! §2.3): one that slips at its setting, and one that cuts out.
//!
//! - A **slip clutch** is a spring-loaded [`Clutch`] at its setting. What it saves it pays for in heat: its plates are one
//!   lump, and past 250 °C an organic facing fades, down to two fifths of its grip at 400 °C (the design's §2.2), so a jam
//!   left on burns it and it then carries less. Stood out over a winter its plates rust together: it holds several times its
//!   setting and protects nothing, until it has been made to slip and scrubbed itself clean.
//! - A **cam clutch** drives through sprung cams that are thrown in at its setting. Then it carries only the drag of the
//!   cams riding round, and it stays out while its input turns fast; slowed, the springs push the cams back into the next
//!   notch and it drives again (makers' cut-out clutches for PTO shafts re-engage below about a third to a half of
//!   540 rpm).

use kn_units::{Joules, JoulesPerKelvin, Kelvin, NewtonMeters, Radians, RadiansPerSecond, WattsPerKelvin};

use super::plate::{Clutch, ClutchSpec, stuck};
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// Where an organic facing starts to fade and where it has faded all it will, °C, and what is left of its grip there.
const FADES: (f64, f64) = (250.0, 400.0);
const FADED: f64 = 0.4;
/// The slip that scrubs a rust bond to a third, rad.
const SCRUBS: f64 = 1.5;

/// A slip clutch's make besides its plates.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlipClutchSpec {
    /// Its plates.
    pub plates: ClutchSpec,
    /// The torque its springs are set for.
    pub setting: NewtonMeters,
    /// What its plates take a kelvin.
    pub capacity: JoulesPerKelvin,
    /// What they give the air a kelvin.
    pub cooling: WattsPerKelvin,
}

/// A spring-loaded slip clutch.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SlipClutch {
    spec: SlipClutchSpec,
    clutch: Clutch,
    air: Kelvin,
    celsius: f64,
    /// The hottest it has been, °C: a facing once burnt stays so.
    worst: f64,
    /// How many times its setting its rust holds past it.
    rust: f64,
    heat: f64,
    /// Its slip since it last held, rad.
    slipped: f64,
}

impl SlipClutch {
    /// A slip clutch from `input` to `output`, as set, at the air's temperature.
    pub fn new(line: &mut Driveline, (input, output): (Shaft, Shaft), spec: SlipClutchSpec, air: Kelvin) -> Self {
        let mut clutch = Clutch::new(line, input, Some(output), spec.plates);
        clutch.set_clamp(clutch.clamp_for(spec.setting));
        let celsius = air.to_celsius();
        Self { spec, clutch, air, celsius, worst: celsius, rust: 0.0, heat: 0.0, slipped: 0.0 }
    }

    /// Rusts its plates together: they hold `times` its setting on top of its own.
    pub fn seize(&mut self, times: f64) {
        self.rust = times.max(0.0);
    }

    /// The torque it holds now.
    #[must_use]
    pub fn holds(&self) -> NewtonMeters {
        self.clutch.capacity()
    }

    /// Whether its plates are still rusted enough to hold a fifth over its setting.
    #[must_use]
    pub fn seized(&self) -> bool {
        self.rust > 0.2
    }

    /// Whether it slipped over the last step.
    #[must_use]
    pub const fn slipping(&self) -> bool {
        !self.clutch.sticking()
    }

    /// Its slip since it last held.
    #[must_use]
    pub const fn slipped(&self) -> Radians {
        Radians::new(self.slipped)
    }

    /// Its plates' temperature.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        Kelvin::from_celsius(self.celsius).unwrap_or(self.air)
    }

    /// The share of its facings' grip left for good: 1 until they have been past their fade.
    #[must_use]
    pub fn left(&self) -> f64 {
        // Half of what it lost hot it never gets back.
        0.5 * (1.0 + faded(self.worst))
    }

    /// The heat it has made.
    #[must_use]
    pub const fn heat_made(&self) -> Joules {
        self.clutch.slip_energy()
    }

    /// Its plates' clutch.
    #[must_use]
    pub const fn plates(&self) -> &Clutch {
        &self.clutch
    }
}

/// An organic facing's share of its grip at `celsius`.
fn faded(celsius: f64) -> f64 {
    let (from, to) = FADES;
    1.0 - (1.0 - FADED) * ((celsius - from) / (to - from)).clamp(0.0, 1.0)
}

impl Part for SlipClutch {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        self.clutch.set_grip((1.0 + self.rust) * faded(self.celsius).min(self.left()));
        self.clutch.prepare(motion, plan);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.clutch.settle(motion, solved);
        let h = motion.step();
        let made = self.clutch.slip_energy().value();
        let gained = made - self.heat;
        self.heat = made;
        if self.clutch.sticking() {
            self.slipped = 0.0;
        } else {
            let by = solved.rate(self.clutch.row()).abs() * h;
            self.slipped += by;
            self.rust *= libm::exp(-by / SCRUBS);
        }
        let (c, g) = (self.spec.capacity.value().max(1e-9), self.spec.cooling.value());
        let air = self.air.to_celsius();
        self.celsius = air + (self.celsius + gained / c - air) * libm::exp(-g * h / c);
        self.worst = self.worst.max(self.celsius);
    }

    fn heat(&self) -> f64 {
        self.clutch.heat()
    }
}

/// A cam clutch's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CamClutchSpec {
    /// The torque its cams are thrown in at.
    pub setting: NewtonMeters,
    /// The share of that the cams still drag with while they are in.
    pub drag: f64,
    /// Its input's speed below which its cams go back.
    pub returns: RadiansPerSecond,
    /// Its notches a turn.
    pub notches: f64,
}

/// A cam cut-out clutch.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CamClutch {
    spec: CamClutchSpec,
    row: RowId,
    input: Shaft,
    out: bool,
    /// How far it has slipped since its cams went in, rad.
    slipped: f64,
    start: f64,
    cuts: u64,
    heat: f64,
}

impl CamClutch {
    /// A cam clutch from `input` to `output`, driving.
    pub fn new(line: &mut Driveline, (input, output): (Shaft, Shaft), spec: CamClutchSpec) -> Self {
        let row = line.row((input, 1.0), Some((output, -1.0)), RowKind::friction(spec.setting.value()));
        Self { spec, row, input, out: false, slipped: 0.0, start: 0.0, cuts: 0, heat: 0.0 }
    }

    /// Whether it has cut out.
    #[must_use]
    pub const fn out(&self) -> bool {
        self.out
    }

    /// How many times it has cut out.
    #[must_use]
    pub const fn cuts(&self) -> u64 {
        self.cuts
    }

    fn cap(&self) -> f64 {
        self.spec.setting.value() * if self.out { self.spec.drag } else { 1.0 }
    }
}

impl Part for CamClutch {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        if self.out && motion.rate(self.input).abs() < self.spec.returns.value() {
            // The cams drop as the next notch comes under them; at rest on one they are in it already.
            let notch = core::f64::consts::TAU / self.spec.notches.max(1.0);
            let past = self.slipped.rem_euclid(notch);
            if past < self.start.abs() * motion.step() || self.start.abs() < 1e-3 {
                self.out = false;
            }
        }
        plan.set(self.row, RowKind::friction(self.cap()));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let (force, end) = (solved.force(self.row), solved.rate(self.row));
        self.heat += (-force * 0.5 * (self.start + end) * motion.step()).max(0.0);
        self.start = end;
        if self.out {
            self.slipped += end.abs() * motion.step();
        } else if !stuck(end, motion.fastest()) && force.abs() >= self.cap() * (1.0 - 1e-9) {
            (self.out, self.slipped) = (true, 0.0);
            self.cuts += 1;
        }
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}
