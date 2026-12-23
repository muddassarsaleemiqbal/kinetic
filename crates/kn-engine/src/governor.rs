//! The speed governor (`machines-engines.md` §3.5): a droop or isochronous PI law on the tooth sensor's speed, its
//! gains placed from the shaft's inertia and the engine's torque per unit rack (Kundur 1994, §9.1.1; ISO 8528-5's
//! classes are the test), with anti-windup. It acts only through the fuel: the cylinders' own injection timing and
//! the rack's lag are its delay, never an implicit damping on the shaft.
//!
//! ```text
//! ω_ref = ω_set (1 − R_droop · u / u_rated)                      (R_droop = 0 isochronous)
//! u     = clamp(K_p e + K_i ∫e dt, 0, 1),   e = ω_ref − ω_sensor
//! J s² + K K_p s + K K_i = 0  with a double root at −a:  K_p = 2 a J / K,  K_i = a² J / K
//! ```

mod flyweights;
#[cfg(test)]
mod tests;

pub use flyweights::Flyweights;

/// A speed governor: a controller's PI law, or a pair of weights.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Governor {
    /// Speed set point, rad/s.
    pub setpoint: f64,
    /// Droop, fraction of set speed from no load to full rack (0 isochronous).
    pub droop: f64,
    /// Proportional gain, rack per rad/s.
    pub kp: f64,
    /// Integral gain, rack per rad.
    pub ki: f64,
    /// The integral's state (rack).
    pub integral: f64,
    /// The output (rack).
    pub output: f64,
    /// The weights that move the rack in the controller's place, where it has them.
    #[serde(default)]
    pub weights: Option<Flyweights>,
}

impl Governor {
    /// Gains placed for a double closed-loop pole at `-a` (rad/s) on a shaft of inertia `inertia` (kg·m²) where full
    /// rack gives `torque` (N·m).
    #[must_use]
    pub fn placed(setpoint: f64, droop: f64, inertia: f64, torque: f64, a: f64) -> Self {
        let k = torque.max(1e-6);
        Self {
            setpoint,
            droop,
            kp: 2.0 * a * inertia / k,
            ki: a * a * inertia / k,
            integral: 0.0,
            output: 0.0,
            weights: None,
        }
    }

    /// One with weights and a spring, that lets the engine fall by `droop` of `setpoint` from no load to all it has.
    #[must_use]
    pub const fn mechanical(setpoint: f64, droop: f64) -> Self {
        let weights = Some(Flyweights::new());
        Self { setpoint, droop, kp: 0.0, ki: 0.0, integral: 0.0, output: 1.0, weights }
    }

    /// Updates over `dt` on the sensor's `speed`; returns the rack.
    pub fn update(&mut self, speed: f64, dt: f64) -> f64 {
        if let Some(w) = &mut self.weights {
            self.output = w.step(self.output, speed / self.setpoint.max(1e-9), self.droop, dt);
            return self.output;
        }
        let reference = self.setpoint * (1.0 - self.droop * self.output);
        let e = reference - speed;
        let candidate = self.integral + self.ki * e * dt;
        let raw = self.kp * e + candidate;
        // Anti-windup: integrate only while the output is free, or when the error leads back inside.
        if (0.0..=1.0).contains(&raw) || (raw > 1.0 && e < 0.0) || (raw < 0.0 && e > 0.0) {
            self.integral = candidate.clamp(-1.0, 2.0);
        }
        self.output = (self.kp * e + self.integral).clamp(0.0, 1.0);
        self.output
    }
}
