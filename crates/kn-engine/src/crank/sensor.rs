//! The governor's speed sensor: a tone ring read once per firing interval (`machines-engines.md` §3.5; §17.6a's
//! sensors at their tone ring). The speed is the interval's angle over the time between its edges, each edge's time
//! interpolated within the step, so the crank-angle ripple does not alias into the fuel at 240 Hz.

/// After this long with no edge the sensor reads zero, s.
const TIMEOUT: f64 = 0.5;

/// A tooth-period sensor.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ToothSensor {
    /// The angle between edges (the firing interval), rad.
    pub interval: f64,
    /// The next edge's absolute crank angle, rad.
    next: f64,
    /// The last edge's time, s (negative before the first).
    last: f64,
    /// The reading, rad/s.
    pub speed: f64,
}

impl ToothSensor {
    /// A sensor with edges every `interval` from `theta` on.
    #[must_use]
    pub fn new(interval: f64, theta: f64) -> Self {
        Self { interval, next: theta + interval, last: -1.0, speed: 0.0 }
    }

    /// Reads the crank's move from `theta0` at time `t0` to `theta1` over `dt`.
    pub fn read(&mut self, theta0: f64, theta1: f64, t0: f64, dt: f64) {
        if theta1 < self.next - 2.0 * self.interval {
            // Turned back a whole interval: re-arm below.
            self.next = theta1 + self.interval;
        }
        while theta1 >= self.next && theta1 > theta0 {
            let t = t0 + dt * ((self.next - theta0) / (theta1 - theta0)).clamp(0.0, 1.0);
            if self.last >= 0.0 && t > self.last {
                self.speed = self.interval / (t - self.last);
            }
            self.last = t;
            self.next += self.interval;
        }
        if self.last >= 0.0 && t0 + dt - self.last > TIMEOUT {
            self.speed = 0.0;
        }
    }
}
