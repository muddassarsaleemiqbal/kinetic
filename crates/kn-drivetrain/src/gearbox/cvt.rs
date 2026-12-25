//! A belt or chain CVT (`gearbox_cvt`, `machines-drivetrain.md` §4.5): a geared row from input to output whose ratio
//! `i = ω_in / ω_out` is set each step within `[i_min, i_max]`, holding while the torque on the input pulley is within
//! the clamping friction's `τ_max = 2 μ F r_p / cos α` and slipping at it beyond (a V-belt's wedge on two sheave faces:
//! Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, §17-2, the wedge's `1 / sin` there
//! taken as the design gives it). The input pulley's pitch radius follows the ratio with the two radii's sum held,
//! `r_in = S / (1 + i)`, which is the belt's length to first order (an **estimate** of the geometry: the exact length
//! adds the wrap's change, `docs/decisions.md` §212).
//!
//! **Slip scores its pulleys.** A push belt creeps by a per cent or two and does no harm; past that its elements weld to the sheaves and tear out (van Drogen and van der
//! Laan, *Determination of Variator Robustness Under Macro Slip Conditions for a Push Belt CVT*, SAE 2004-01-0480). The score's depth is Archard's, `K / H · F s / A`, on the faces' track at
//! this radius, with the severe-wear constant of steel on steel in poor oil. As it grows to the depth of the elements' own profile it carries the oil that should be squeezed out, and the belt holds less.

use kn_units::{Meters, NewtonMeters, Newtons, Radians};

use super::Solenoid;
use super::mesh::MeshLoss;
use crate::clutch::stuck;
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A CVT's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CvtSpec {
    /// The least and greatest ratio.
    pub range: [f64; 2],
    /// The two pulleys' pitch radii summed.
    pub radii: Meters,
    /// The belt's friction on the sheaves.
    pub friction: f64,
    /// The sheaves' half-angle.
    pub sheave: Radians,
    /// The width of the track its belt's elements touch on each sheave face.
    pub track: Meters,
    /// The share of its input's torque it passes on: the belt's bending and creeping, and its pump, take the rest.
    pub efficiency: f64,
}

/// A CVT.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cvt {
    spec: CvtSpec,
    input: Shaft,
    output: Shaft,
    row: RowId,
    loss: MeshLoss,
    ratio: f64,
    clamp: f64,
    torque: f64,
    slipping: bool,
    /// Its belt's slip at the last step's start, rad/s, and the heat its slip has made, J.
    #[serde(default)]
    slid: (f64, f64),
    /// What feeds its pulleys' cylinders, and how deep its faces are scored, m.
    valve: Solenoid,
    scored: f64,
}

/// The slide past which a belt's elements weld, a share of the pulley's speed; the severe wear, `K / H`, m²/N (`K` 2e-4 on 7 GPa, an
/// **estimate** from Rabinowicz's table for like metals, poorly oiled); the depth that spoils a face and the share of its friction that is then gone.
const CREEPS: f64 = 0.03;
/// The slide under which it only creeps, whatever its speed, m/s.
const SLIDES: f64 = 0.1;
const TEARS: f64 = 3e-14;
const SPOILT: (f64, f64) = (10e-6, 0.4);

impl Cvt {
    /// A CVT from `input` to `output` at its greatest ratio, unclamped.
    pub fn new(line: &mut Driveline, input: Shaft, output: Shaft, spec: CvtSpec) -> Self {
        let ratio = spec.range[1];
        let row = line.row((input, 1.0), Some((output, -ratio)), RowKind::OPEN);
        let loss = MeshLoss::new(line, input, spec.efficiency);
        Self {
            spec,
            input,
            output,
            row,
            loss,
            ratio,
            clamp: 0.0,
            torque: 0.0,
            slipping: false,
            slid: (0.0, 0.0),
            valve: Solenoid::Sound,
            scored: 0.0,
        }
    }

    /// Asks for a ratio, held within the range.
    pub fn set_ratio(&mut self, ratio: f64) {
        let [lo, hi] = self.spec.range;
        if ratio.is_finite() {
            self.ratio = ratio.clamp(lo, hi);
        }
    }

    /// The ratio.
    #[must_use]
    pub const fn ratio(&self) -> f64 {
        self.ratio
    }

    /// Sets the sheaves' clamping force, as its controller asks for it.
    pub fn set_clamp(&mut self, force: Newtons) {
        let asked = force.value().max(0.0);
        self.clamp = self.valve.gives(asked, asked);
    }

    /// The clamping force that holds `torque` on the input pulley with sound faces.
    #[must_use]
    pub fn clamp_for(&self, torque: NewtonMeters) -> Newtons {
        let grip = 2.0 * self.spec.friction * self.pitch().value();
        Newtons::new(torque.value().max(0.0) * libm::cos(self.spec.sheave.value()) / grip)
    }

    /// Has the cylinders that clamp it fed by a valve in this state.
    pub const fn set_valve(&mut self, valve: Solenoid) {
        self.valve = valve;
    }

    /// How its cylinders are fed.
    #[must_use]
    pub const fn valve(&self) -> Solenoid {
        self.valve
    }

    /// How deep its sheaves' faces are scored.
    #[must_use]
    pub const fn scored(&self) -> Meters {
        Meters::new(self.scored)
    }

    /// New pulleys and a new belt.
    pub const fn renew(&mut self) {
        self.scored = 0.0;
    }

    /// The belt's friction on its faces as they are.
    fn friction(&self) -> f64 {
        let (deep, gone) = SPOILT;
        self.spec.friction * (1.0 - gone * (self.scored / deep).min(1.0))
    }

    /// The input pulley's pitch radius at the ratio, `S / (1 + i)`.
    #[must_use]
    pub fn pitch(&self) -> Meters {
        Meters::new(self.spec.radii.value() / (1.0 + self.ratio))
    }

    /// The torque the belt holds on the input pulley, `2 μ F r_p / cos α`.
    #[must_use]
    pub fn capacity(&self) -> NewtonMeters {
        let c = libm::cos(self.spec.sheave.value());
        let t = if c > 0.0 { 2.0 * self.friction() * self.clamp * self.pitch().value() / c } else { 0.0 };
        NewtonMeters::new(t)
    }

    /// The torque on its input over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    fn slip(&self, motion: &Motion<'_>) -> f64 {
        motion.rate(self.input) - self.ratio * motion.rate(self.output)
    }

    /// Whether the belt slipped over the last step.
    #[must_use]
    pub const fn slipping(&self) -> bool {
        self.slipping
    }
}

impl Part for Cvt {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        plan.set_ratios(self.row, 1.0, -self.ratio);
        plan.set(self.row, RowKind::friction(self.capacity().value()));
        self.loss.prepare(plan, self.torque, motion.rate(self.input));
        self.slid.0 = self.slip(motion);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = solved.force(self.row);
        let slip = self.slip(motion);
        self.slid.1 += (-self.torque * 0.5 * (self.slid.0 + slip) * motion.step()).max(0.0);
        self.loss.settle(motion, solved);
        self.slipping = !stuck(slip, motion.fastest());
        let slides = slip.abs() * self.pitch().value();
        if slip.abs() > CREEPS * motion.rate(self.input).abs() && slides > SLIDES {
            let area = core::f64::consts::TAU * self.pitch().value() * self.spec.track.value();
            self.scored += TEARS * self.clamp * slides * motion.step() / area.max(f64::MIN_POSITIVE);
        }
    }

    fn heat(&self) -> f64 {
        self.slid.1 + self.loss.heat()
    }
}
