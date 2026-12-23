//! Hooke's universal joint and the constant-velocity joint (`universal_joint`, `cv_joint`; `machines-drivetrain.md`
//! §5.1), each a ratio row between two leaf hinges.
//!
//! A Hooke joint at articulation `β` turns its output to `tan θ₂ = cos β tan θ₁`, so `ω₂ / ω₁ = cos β / (1 − sin²β
//! sin²θ₁)`, rippling at twice the shaft's frequency between `cos β` and `1 / cos β` (Wilson and Sadler, *Kinematics
//! and Dynamics of Machinery*, 3rd ed. 2003, ch. 9). Its row is rigid at the ratio taken at the step's middle angle,
//! `ω₂ − g ω₁ = −e / h`, `e` the output's departure from the exact angle relation, so the phase never drifts. A
//! constant-velocity joint holds `ω₂ = ω₁` exactly, a ratio coupling.

use core::f64::consts::PI;

use kn_units::{NewtonMeters, Radians, RadiansPerSecond};

use crate::line::{Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// A Hooke's joint from `input` to `output`.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HookeJoint {
    input: Shaft,
    output: Shaft,
    row: RowId,
    angle: f64,
    phase: f64,
    rest: Option<f64>,
    torque: f64,
    /// The output's rate at the last step's end, rad/s.
    #[serde(default)]
    rate: f64,
    /// Whether it drives: a joint broken, or pulled off its splines, turns nothing.
    parted: bool,
}

impl HookeJoint {
    /// A joint at articulation `angle`, the input's yoke at `θ₁ = 0` where the shafts stand at the first step.
    pub fn new(line: &mut Driveline, input: Shaft, output: Shaft, angle: Radians) -> Self {
        let row = line.row((output, 1.0), Some((input, -1.0)), RowKind::friction(RIGID));
        Self { input, output, row, angle: angle.value(), phase: 0.0, rest: None, torque: 0.0, rate: 0.0, parted: false }
    }

    /// The same joint with its input yoke `phase` ahead of where it stands at the first step (a second joint on a
    /// shaft whose yokes lie in one plane is a quarter turn on from the first).
    #[must_use]
    pub const fn phased(mut self, phase: Radians) -> Self {
        self.phase = phase.value();
        self
    }

    /// Moves its input yoke's `phase`: the plane it is bent in, turning about its shaft as what it joins turns.
    pub fn set_phase(&mut self, phase: Radians) {
        self.phase = phase.value();
    }

    /// Parts it, so that neither shaft turns the other (a yoke broken, splines pulled apart), or joins it again as its
    /// shafts then stand.
    pub fn part(&mut self, parted: bool) {
        if parted != self.parted {
            self.parted = parted;
            self.rest = None;
        }
    }

    /// Sets the articulation (from the suspension's pose).
    pub fn set_angle(&mut self, angle: Radians) {
        self.angle = angle.value();
    }

    /// The output's speed over the input's at input angle `theta`, `cos β / (1 − sin²β sin²θ)`.
    #[must_use]
    pub fn ratio(&self, theta: f64) -> f64 {
        let (sb, st) = (libm::sin(self.angle), libm::sin(theta + self.phase));
        libm::cos(self.angle) / (1.0 - sb * sb * st * st)
    }

    /// The torque on its output over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// How fast its output turned at the end of the last step.
    #[must_use]
    pub const fn rate(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }

    /// The output's angle less the input's for input angle `theta`: `atan2(cos β sin t, cos t) − t`, wrapped, `t` the
    /// yoke's angle `θ + phase`.
    fn lag(&self, theta: f64) -> f64 {
        let t = theta + self.phase;
        let d = libm::atan2(libm::cos(self.angle) * libm::sin(t), libm::cos(t)) - t;
        let turns = libm::floor((d + PI) / (2.0 * PI));
        d - 2.0 * PI * turns
    }
}

impl Part for HookeJoint {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        if self.parted {
            plan.set(self.row, RowKind::friction(0.0));
            return;
        }
        let (t1, t2) = (motion.angle(self.input), motion.angle(self.output));
        let lag = self.lag(t1);
        let rest = *self.rest.get_or_insert(t2 - t1 - lag);
        let h = motion.step();
        let mid = t1 + 0.5 * h * motion.rate(self.input);
        // Where the output should be at the step's end, and the ratio at the step's middle.
        let error = t2 - (t1 + lag + rest);
        plan.set_ratios(self.row, 1.0, -self.ratio(mid));
        let rate = if h > 0.0 { -error / h } else { 0.0 };
        plan.set(self.row, RowKind::Bounded { cap: RIGID, slope: 0.0, rate });
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.rate = motion.rate(self.output);
        self.torque = solved.force(self.row);
    }
}

/// A constant-velocity joint: `ω₂ = ω₁` held exactly at any articulation up to its limit.
#[derive(Clone, Copy, Debug)]
pub struct CvJoint;

impl CvJoint {
    /// A joint from `input` to `output`, a ratio coupling.
    pub fn new(line: &mut Driveline, input: Shaft, output: Shaft) -> Self {
        line.couple(&[(input, 1.0), (output, -1.0)]);
        Self
    }
}
