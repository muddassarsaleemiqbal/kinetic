//! A friction clutch or brake (`clutch_friction`, `machines-drivetrain.md` §2.1–§2.2): one bounded row between its
//! two shafts, or on one shaft against its housing for a brake.
//!
//! Its capacity is Shigley's for uniform wear, `τ_cap = N μ F r_eff` with `r_eff = (r_o + r_i) / 2` (Budynas and
//! Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, §16.5). The row holds the slip at zero while
//! the torque that takes is within the cap, and slips at the cap otherwise, both inside the solver's exact block solve
//! (`docs/decisions.md` §123), so lock-up is exact and nothing chatters. The cap follows one Stribeck curve
//! ([`Stribeck`]), linearised about the slip at the step's start and read by the solver at its iterate, so the slipping
//! cap is the end-of-step slip's (§2.1); the linearisation's fall is held to no faster than the step can follow
//! ([`ClutchSpec::runaway`]).

use kn_units::{Joules, KilogramMetersSquared, Meters, NewtonMeters, Newtons};

use super::friction::Stribeck;
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A slip this small against the line's speeds is no slip: the solver's lock-up leaves the row's rate at its block
/// solve's rounding, which grows with the speeds and the rows the block holds (2e-9 rad/s at 150 rad/s through a
/// gearbox and a compliant half-shaft; 3e-9 rad/s on a held ring while its sun turned at 60 rad/s, so the scale is the
/// fastest shaft's, not the clutch's own two).
pub(crate) const STUCK: f64 = 1e-9;

/// Whether a slip `slip` is no slip on a line whose fastest shaft turns at `fastest` ([`Motion::fastest`]).
pub(crate) fn stuck(slip: f64, fastest: f64) -> bool {
    slip.abs() <= STUCK * 2.0 * (1.0 + fastest)
}

/// A friction clutch's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ClutchSpec {
    /// Friction faces (two for a single dry disc).
    pub faces: f64,
    /// The facings' outer radius.
    pub outer: Meters,
    /// The facings' inner radius.
    pub inner: Meters,
    /// The facings' friction.
    pub friction: Stribeck,
    /// The lighter side's inertia, which bounds how fast the linearised cap may fall with the slip: its fall is held
    /// to `I / (2 h)` so the slip a falling cap lets loose never runs away inside one step (runaway time
    /// `I / |dτ/dω|`, `machines-drivetrain.md` §2.1). Zero takes the cap at the step's start slip, with no fall.
    pub runaway: KilogramMetersSquared,
}

impl ClutchSpec {
    /// The effective radius for uniform wear, `(r_o + r_i) / 2`, m.
    #[must_use]
    pub fn radius(&self) -> f64 {
        0.5 * (self.outer.value() + self.inner.value())
    }
}

/// A friction clutch, or a brake when it has no output shaft.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Clutch {
    spec: ClutchSpec,
    input: Shaft,
    output: Option<(Shaft, f64)>,
    row: RowId,
    clamp: f64,
    /// Its friction now over its make's: faded, glazed, oiled.
    grip: f64,
    sticking: bool,
    flips: u64,
    start_slip: f64,
    heat: f64,
    torque: f64,
}

impl Clutch {
    /// A clutch between `input` and `output` (its slip `ω_in − ω_out`), or a brake on `input` against its housing,
    /// open until clamped.
    pub fn new(line: &mut Driveline, input: Shaft, output: Option<Shaft>, spec: ClutchSpec) -> Self {
        Self::geared(line, input, output.map(|o| (o, 1.0)), spec)
    }

    /// A clutch on `input` that drives `output` through a fixed gear of ratio `ratio = ω_in / ω_out` when it holds
    /// (a powershift pack or a gear's synchroniser on its shaft, `machines-drivetrain.md` §4.1, §4.4): its slip is
    /// `ω_in − i ω_out`, and the torque it puts on the output is `−i` times that on its input.
    pub fn geared(line: &mut Driveline, input: Shaft, output: Option<(Shaft, f64)>, spec: ClutchSpec) -> Self {
        let row = line.row((input, 1.0), output.map(|(o, i)| (o, -i)), RowKind::OPEN);
        Self {
            spec,
            input,
            output,
            row,
            clamp: 0.0,
            grip: 1.0,
            sticking: false,
            flips: 0,
            start_slip: 0.0,
            heat: 0.0,
            torque: 0.0,
        }
    }

    /// Sets the clamping force (the diaphragm spring's at the pedal's travel, or the piston's).
    pub fn set_clamp(&mut self, force: Newtons) {
        self.clamp = if force.value() > 0.0 { force.value() } else { 0.0 };
    }

    /// Sets its friction to `share` of its make's, at every slip (faded, glazed, oiled).
    pub fn set_grip(&mut self, share: f64) {
        self.grip = if share > 0.0 { share } else { 0.0 };
    }

    /// The clamping force.
    #[must_use]
    pub const fn clamp(&self) -> Newtons {
        Newtons::new(self.clamp)
    }

    /// The torque it holds stuck, `N μ_s F r`.
    #[must_use]
    pub fn capacity(&self) -> NewtonMeters {
        NewtonMeters::new(self.per_mu() * self.spec.friction.stuck)
    }

    /// The clamp that gives a capacity of `torque` stuck.
    #[must_use]
    pub fn clamp_for(&self, torque: NewtonMeters) -> Newtons {
        let per = self.spec.faces * self.spec.friction.stuck * self.spec.radius() * self.grip;
        Newtons::new(if per > 0.0 { torque.value() / per } else { 0.0 })
    }

    /// Whether it held its slip at zero over the last step.
    #[must_use]
    pub const fn sticking(&self) -> bool {
        self.sticking
    }

    /// How many times it has gone from sticking to slipping or back.
    #[must_use]
    pub const fn flips(&self) -> u64 {
        self.flips
    }

    /// The torque it carried over the last step, on its input (positive driving the input forward).
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The slip energy it has turned to heat.
    #[must_use]
    pub const fn slip_energy(&self) -> Joules {
        Joules::new(self.heat)
    }

    /// Its row.
    #[must_use]
    pub const fn row(&self) -> RowId {
        self.row
    }

    /// The slip at the last step's start, rad/s.
    pub(crate) const fn start_slip(&self) -> f64 {
        self.start_slip
    }

    /// `N F r`, the capacity per unit friction coefficient of its make.
    fn per_mu(&self) -> f64 {
        self.spec.faces * self.clamp * self.spec.radius() * self.grip
    }

    /// The slip `ω_in − i ω_out`.
    fn slip(&self, motion: &Motion<'_>) -> f64 {
        motion.rate(self.input) - self.output.map_or(0.0, |(o, i)| i * motion.rate(o))
    }

    /// The bounded row's kind for a step from a slip of `slip`: the cap's tangent there, its fall held to what the
    /// step can follow.
    pub(crate) fn kind_at(&self, slip: f64, step: f64) -> RowKind {
        let k = self.per_mu();
        let s = slip.abs();
        let f = &self.spec.friction;
        let most = if step > 0.0 { 0.5 * self.spec.runaway.value() / step } else { 0.0 };
        let slope = (k * f.slope(s)).max(-most).min(0.0);
        RowKind::Bounded { cap: k * f.mu(s) - slope * s, slope, rate: 0.0 }
    }
}

impl Part for Clutch {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        self.start_slip = self.slip(motion);
        plan.set(self.row, self.kind_at(self.start_slip, motion.step()));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let force = solved.force(self.row);
        let end = solved.rate(self.row);
        self.torque = force;
        // The trapezoid rule on the slip, exact for the work of a steady torque between rigid inertias.
        self.heat += (-force * 0.5 * (self.start_slip + end) * motion.step()).max(0.0);
        let sticking = stuck(end, motion.fastest()) && self.clamp > 0.0;
        if sticking != self.sticking {
            self.flips += 1;
        }
        self.sticking = sticking;
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}
