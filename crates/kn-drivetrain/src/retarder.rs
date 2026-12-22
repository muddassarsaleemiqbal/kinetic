//! Retarders (`retarder`, `machines-drivetrain.md` §3.2): a wear-free brake on a driveline shaft that turns the
//! vehicle's motion into heat, braking a heavy vehicle on a long descent without its service brakes.
//!
//! - **Hydrodynamic:** a rotor pumps oil against a stator in a torus filled to `u`, its torque the fluid coupling's
//!   `τ = −u ρ c D⁵ ω |ω|` (the similarity law of a hydrodynamic machine: Naunheimer et al., *Automotive
//!   Transmissions*, 2nd ed. 2011, on hydrodynamic retarders; Kotwicki 1982 for the converter), held to its rated
//!   torque; its heat is for the engine's coolant.
//! - **Eddy-current:** a steel rotor turning in a stator's excited field, its torque the induction brake's peaked
//!   curve `τ = −u² τ_max · 2 (ω/ω_k) / (1 + (ω/ω_k)²)` (Wouterse, "Critical torque and speed of eddy current brake
//!   with widely separated soft iron poles", *IEE Proceedings B* 138 (4), 1991), its excitation `u` the share of its
//!   rated field current drawn from the vehicle's bus; the heat goes to the air.
//!
//! Its torque is solved implicitly where it falls with speed, as a drive's damping (`Plan::drive`): `c = −∂τ/∂ω`
//! where positive, the rest of its line explicit at the step's start, as the converter's skew part is
//! (`converter/unit.rs`). Past an eddy-current brake's peak its torque falls as the speed rises, a negative damping,
//! which stays explicit. The torque it reports is what the solver applied, the drive's line at the end rate, and its
//! heat is the work that torque did over the step, `−τ (ω₀ + ω₁) / 2`.

use kn_units::{Joules, NewtonMeters, RadiansPerSecond, Watts};

use crate::line::{Motion, Part, Plan, Shaft, Solved};

/// How a retarder makes its torque.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum RetarderLaw {
    /// A hydrodynamic retarder: `τ = −u k ω |ω|` up to `cap`, `k = ρ c D⁵` (N·m·s²).
    Hydrodynamic {
        /// `ρ c D⁵`, N·m·s².
        k: f64,
        /// Its rated (greatest) torque, N·m.
        cap: f64,
    },
    /// An eddy-current retarder: `τ = −u² τ_max 2 x / (1 + x²)`, `x = ω / ω_k`.
    EddyCurrent {
        /// Its peak torque at full excitation, N·m.
        peak: f64,
        /// The speed of its peak, rad/s.
        critical: f64,
    },
}

impl RetarderLaw {
    /// A hydrodynamic retarder giving `rated` N·m full at `speed` rad/s and no more above it.
    #[must_use]
    pub fn hydrodynamic(rated: NewtonMeters, speed: RadiansPerSecond) -> Self {
        let w = speed.value();
        let k = if w > 0.0 { rated.value().abs() / (w * w) } else { 0.0 };
        Self::Hydrodynamic { k, cap: rated.value().abs() }
    }

    /// The torque at `omega` with control `u` (fill or excitation, 0 to 1), and its slope `∂τ/∂ω`.
    #[must_use]
    pub fn torque(&self, omega: f64, u: f64) -> (f64, f64) {
        let u = u.clamp(0.0, 1.0);
        match *self {
            Self::Hydrodynamic { k, cap } => {
                let tau = u * k * omega * omega.abs();
                if tau.abs() >= cap { (-cap * omega.signum(), 0.0) } else { (-tau, -2.0 * u * k * omega.abs()) }
            }
            Self::EddyCurrent { peak, critical } => {
                if critical <= 0.0 {
                    return (0.0, 0.0);
                }
                let x = omega / critical;
                let d = 1.0 + x * x;
                let scale = u * u * peak;
                (-scale * 2.0 * x / d, -scale * 2.0 * (1.0 - x * x) / (d * d * critical))
            }
        }
    }
}

/// A retarder on a shaft, reacting on the housing.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Retarder {
    law: RetarderLaw,
    rotor: Shaft,
    control: f64,
    line: (f64, f64),
    /// The rotor's rate at the step's start.
    start: f64,
    torque: f64,
    power: f64,
    heat: f64,
}

impl Retarder {
    /// A retarder of `law` on `rotor`, off.
    #[must_use]
    pub const fn new(rotor: Shaft, law: RetarderLaw) -> Self {
        Self { law, rotor, control: 0.0, line: (0.0, 0.0), start: 0.0, torque: 0.0, power: 0.0, heat: 0.0 }
    }

    /// Sets its control from the next step: the hydrodynamic retarder's fill, the eddy-current retarder's excitation,
    /// 0 (off) to 1 (full).
    pub fn set(&mut self, control: f64) {
        self.control = if control.is_nan() { 0.0 } else { control.clamp(0.0, 1.0) };
    }

    /// Gives it another law from the next step: an eddy-current brake's peak moves up in speed as its rotor's iron heats
    /// and resists more.
    pub const fn set_law(&mut self, law: RetarderLaw) {
        self.law = law;
    }

    /// Its control.
    #[must_use]
    pub const fn control(&self) -> f64 {
        self.control
    }

    /// Its law.
    #[must_use]
    pub const fn law(&self) -> &RetarderLaw {
        &self.law
    }

    /// The torque it put on its rotor over the last step (against the rotation); the housing takes its opposite.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The heat it made over the last step, `−τ (ω₀ + ω₁) / 2`.
    #[must_use]
    pub const fn heat_rate(&self) -> Watts {
        Watts::new(self.power)
    }

    /// The heat it has made since it was built.
    #[must_use]
    pub const fn heat_made(&self) -> Joules {
        Joules::new(self.heat)
    }
}

impl Part for Retarder {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let w = motion.rate(self.rotor);
        let (tau, slope) = self.law.torque(w, self.control);
        // `τ ≈ τ₀ + s (ω − ω₀)`: the falling part `−s` implicit as the drive's damping, the rest at `ω₀`.
        let damping = (-slope).max(0.0);
        let effort = tau + damping * w;
        self.line = (effort, damping);
        self.start = w;
        plan.drive(self.rotor, effort, damping);
    }

    fn settle(&mut self, motion: &Motion<'_>, _: &Solved<'_>) {
        let w = motion.rate(self.rotor);
        let (effort, damping) = self.line;
        self.torque = effort - damping * w;
        // Over the step the rotor turns at the mean of its start and end rates, so this is the kinetic energy the
        // torque took exactly, `J (ω₀² − ω₁²) / 2` for a free rotor.
        self.power = -self.torque * 0.5 * (self.start + w);
        self.heat += self.power * motion.step();
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}
