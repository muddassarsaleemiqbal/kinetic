//! A castored wheel (`docs/catalogue/aero.md`, `landing_gear`): a nosewheel's leg, or a trolley's fork, that turns about an upright pin
//! ahead of where its tyre touches.
//!
//! The tyre's side force comes up a relaxation length `σ` late (B. von Schlippe and R. Dietrich, "Das Flattern eines bepneuten Rades",
//! 1941; Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012, §5.4 and ch. 8), and acts its pneumatic trail behind the patch's middle,
//! itself the castor's trail `e` behind the pin. So with `α` the slip angle of the patch as it moves and `α′` the one its force answers:
//!
//! `σ/V α̇′ + α′ = α`, `I ψ̈ = −(e + t) F_y(α′) − c ψ̇ − k (ψ − ψ₀)`.
//!
//! Nothing here says that it shimmies. The two together swing by themselves wherever Routh's rule says that they do, and what stops them
//! is a trail longer than the relaxation length, the pin's damper `c`, or, once they swing far, the tyre sliding.

#[cfg(test)]
mod tests;

use kn_units::{
    KilogramMetersSquared, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian,
    Newtons, Radians, RadiansPerSecond, Seconds,
};
use libm::{sincos, sqrt};

use crate::brush::{Brush, Slip};

/// The speed below which the slip is read against this speed, m/s.
const LOW: f64 = 2.0;
/// The longest stretch of time a swing is taken in at once, s: a fiftieth of a radian of a 10 Hz shimmy and less.
const FINE: f64 = 5.0e-4;

/// A castor's leg.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Castor {
    /// How far behind its pin its tyre touches.
    pub trail: Meters,
    /// Its tyre's relaxation length across.
    pub relaxation: Meters,
    /// What turns with it, about the pin.
    pub inertia: KilogramMetersSquared,
    /// Its shimmy damper.
    pub damper: NewtonMeterSecondsPerRadian,
    /// The spring that draws it to where it is steered.
    pub spring: NewtonMetersPerRadian,
    /// How far it turns to either side before its stop.
    pub stop: Radians,
}

/// Where a castor stands: turned to port, and the slip angle its tyre's force answers.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Swing {
    /// Its angle to port.
    pub angle: Radians,
    /// How fast it turns to port.
    pub rate: RadiansPerSecond,
    lagged: f64,
}

/// How the pin moves: ahead and to port in the chassis's own axes, how fast the chassis turns to port, and where the leg is steered.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drawn {
    /// Ahead.
    pub ahead: MetersPerSecond,
    /// To port.
    pub port: MetersPerSecond,
    /// The chassis's own turning, to port.
    pub yaw: RadiansPerSecond,
    /// Where it is steered.
    pub steer: Radians,
}

/// What a castor gives its chassis: the tyre's side force at the pin, to the wheel's own port, and the moment to port that the damper, the
/// spring and the stop leave on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Given {
    /// The side force.
    pub across: Newtons,
    /// The moment about the pin.
    pub moment: NewtonMeters,
}

impl Castor {
    /// The least damper that keeps it from shimmying while its tyre grips, at `speed` with a tyre of cornering stiffness `cornering` and pneumatic trail
    /// `pneumatic`, by Routh's rule on the two equations: `(I + c σ/V)(c + (k σ + K e)/V) = (I σ/V)(k + K)`, `K = C (e + t)`.
    #[must_use]
    pub fn asks(&self, speed: MetersPerSecond, cornering: Newtons, pneumatic: Meters) -> NewtonMeterSecondsPerRadian {
        let lag = self.relaxation.value() / speed.value();
        let (inertia, spring) = (self.inertia.value(), self.spring.value());
        let turning = cornering.value() * (self.trail + pneumatic).value();
        let held = spring * lag + turning * self.trail.value() / speed.value();
        let linear = inertia + lag * held;
        let rest = inertia * (held - lag * (spring + turning));
        let root = sqrt((linear * linear - 4.0 * lag * rest).max(0.0));
        NewtonMeterSecondsPerRadian::new(((root - linear) / (2.0 * lag)).max(0.0))
    }

    /// Swings it over `step` on a tyre of `brush` under `load`, `sliding` its sliding friction over its peak, drawn as `drawn` says.
    pub fn step(
        &self,
        swing: &mut Swing,
        (brush, load, sliding): (&Brush, Newtons, f64),
        drawn: &Drawn,
        step: Seconds,
    ) -> Given {
        let parts = (step.value() / FINE).ceil().max(1.0);
        let dt = step.value() / parts;
        let (mut across, mut moment, mut done) = (0.0, 0.0, 0.0);
        while done < parts - 0.5 {
            let (side, turn) = self.part(swing, (brush, load, sliding), drawn, dt);
            (across, moment, done) = (across + side / parts, moment + turn / parts, done + 1.0);
        }
        Given { across: Newtons::new(across), moment: NewtonMeters::new(moment) }
    }

    /// One short stretch of [`Castor::step`]: the side force and the moment left on the chassis.
    fn part(
        &self,
        swing: &mut Swing,
        (brush, load, sliding): (&Brush, Newtons, f64),
        drawn: &Drawn,
        dt: f64,
    ) -> (f64, f64) {
        let (angle, rate) = (swing.angle.value(), swing.rate.value());
        let (sin, cos) = sincos(angle);
        let (ahead, port, trail) = (drawn.ahead.value(), drawn.port.value(), self.trail.value());
        let along = ahead * cos + port * sin;
        let aside = port * cos - ahead * sin - trail * (rate + drawn.yaw.value());
        let rolls = along.abs().max(LOW);
        let behind = rolls * dt / self.relaxation.value();
        swing.lagged = (swing.lagged + behind * aside / rolls) / (1.0 + behind);
        let speeds = [MetersPerSecond::new(along), MetersPerSecond::new(swing.lagged * rolls)];
        let slip = Slip::reading(speeds, speeds[0], MetersPerSecond::new(LOW));
        let force = brush.force(slip, load, sliding).force;
        let across = force[1].value();
        let pneumatic = brush.trail(force, load, sliding).value();
        // Trailing runs the other way when it is pushed back.
        let turned = -across * (trail + pneumatic * along.signum());
        let (damper, spring) = (self.damper.value(), self.spring.value());
        let steer = drawn.steer.value();
        let inertia = self.inertia.value();
        let after =
            (inertia * rate + dt * (turned - spring * (angle - steer))) / (inertia + dt * damper + dt * dt * spring);
        let stop = self.stop.value();
        let next = (angle + after * dt).max(-stop).min(stop);
        let kept = (next - angle) / dt;
        swing.angle = Radians::new(next);
        swing.rate = RadiansPerSecond::new(kept);
        // What the pin's own parts gave the leg, the chassis gets the other way: all that turned it but the tyre.
        (across, turned - inertia * (kept - rate) / dt)
    }
}
