//! Test rigs: a shaft of one inertia that takes the engine as a drive (`τ₀ − c ω`, held at rest within `hold`), and a
//! dynamometer that holds the speed.

use super::Outputs;

/// A rigid shaft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaft {
    /// Angle, rad.
    pub theta: f64,
    /// Speed, rad/s.
    pub omega: f64,
    /// Inertia, kg·m².
    pub inertia: f64,
}

impl Shaft {
    /// Steps with the engine's `out` and a load `load(ω) = l₀ + l₁ ω` on the shaft, implicit in both slopes; returns
    /// the brake torque the load took, N·m.
    pub fn step(&mut self, out: &Outputs, l0: f64, l1: f64, dt: f64) -> f64 {
        let (j, w0) = (self.inertia, self.omega);
        let mut w1 = (j * w0 + dt * (out.torque + l0)) / (j + dt * (out.damping - l1));
        // The hold: at or through rest, the engine's own torque and the load inside breakaway friction stop the shaft.
        if (w0 * w1 <= 0.0 || w1.abs() < 0.05) && w1.abs() < 1.0 && (out.gas + out.inertia + l0).abs() <= out.hold {
            w1 = 0.0;
        }
        self.omega = w1;
        self.theta += w1 * dt;
        -(l0 + l1 * w1)
    }
}
