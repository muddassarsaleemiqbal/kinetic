//! A soft starter (IEC 60947-4-2): a pair of antiparallel thyristors in each line, phase-angle controlled to lower the
//! motor's voltage, then bypassed by an internal contactor once at full voltage.
//!
//! On phasors only the fundamental exists. The thyristors carry the motor's own current and drop the part of the
//! line's voltage their firing angle holds back, largely in quadrature with it (Hughes & Drury, *Electric Motors and
//! Drives*, 5th ed., §7.4: the current falls in proportion to the voltage, the torque with its square, and the drawn
//! power factor falls). This element takes that drop as a series reactance in each line, set each step so the motor's
//! voltage is the fraction `α` of the line's its controller asks for: with the motor's impedance `Z = R + j X` read
//! from the last solve, `|Z| / |Z + j X_s| = α` gives `X_s = −X + √(|Z|²/α² − R²)`. It is exact once the slip settles
//! and lags the slip by a step on a ramp; it conserves the line's real power (a thyristor's conduction loss,
//! `V_T0` times its mean current, is reported, not stamped). Harmonics are not modelled.
//!
//! Its controller ramps `α` linearly from a starting fraction to 1 over a ramp time, holds it down to keep the line
//! current under a limit if one is set, and closes the bypass at the ramp's top. A kick start first holds a high fraction
//! for a few tenths of a second, to break a stuck load away; it is not held under the limit. A soft stop opens the bypass
//! and ramps back down to the starting fraction before it blocks, so a pump's column of water comes to rest with it.

use kn_math::Complex;
use kn_units::{Amps, Seconds, Volts, Watts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The bypass contactor's contact resistance, Ω.
const BYPASS: f64 = 1e-4;
/// A line's reactance before its thyristors first fire, Ω: high enough to read the motor by.
const BLOCKING: f64 = 1e3;
/// The thyristors' on-state threshold voltage, V (an estimate for a line-frequency thyristor).
const THRESHOLD: f64 = 1.0;
/// The mean of `|sin|` over its RMS: a thyristor pair's mean current per RMS ampere, `2√2/π`.
const MEAN_PER_RMS: f64 = 0.900_316_316_157_106;

/// A soft starter. Terminals: line A, B, C, then motor a, b, c.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SoftStarter {
    terminals: [Node; 6],
    /// The starting voltage fraction.
    start: f64,
    /// The ramp's length.
    ramp: Seconds,
    /// The kick before the ramp: its voltage fraction and its length, s.
    kick: Option<(f64, f64)>,
    /// The soft stop's length, s.
    down: f64,
    /// How long it has been ramping down, s.
    stopping: Option<f64>,
    /// The line current it holds the start under, if any.
    limit: Option<Amps>,
    running: bool,
    elapsed: Seconds,
    /// The voltage fraction it asks for now.
    alpha: f64,
    /// Each line's series reactance, Ω.
    reactance: [f64; 3],
    bypassed: bool,
    /// Whether its bypass contactor does not close any more: its thyristors carry the motor for good.
    #[serde(default)]
    pub bypass_dead: bool,
    currents: [Complex; 3],
    ratio: f64,
    loss: f64,
}

impl SoftStarter {
    /// A soft starter ramping from `start` (a fraction of line voltage) to full over `ramp`, stopped.
    #[must_use]
    pub fn new(terminals: [Node; 6], start: f64, ramp: Seconds) -> Self {
        Self {
            terminals,
            start: kn_math::det::clamp(start, 0.05, 1.0),
            ramp,
            kick: None,
            down: 0.0,
            stopping: None,
            limit: None,
            running: false,
            elapsed: Seconds::ZERO,
            alpha: 0.0,
            reactance: [0.0; 3],
            bypassed: false,
            bypass_dead: false,
            currents: [Complex::ZERO; 3],
            ratio: 0.0,
            loss: 0.0,
        }
    }

    /// The same, holding the line current under `limit` while it ramps.
    #[must_use]
    pub fn with_limit(mut self, limit: Amps) -> Self {
        self.limit = Some(limit);
        self
    }

    /// The same, kicking the motor off with `share` of the line's voltage for `length` before the ramp.
    #[must_use]
    pub fn with_kick(mut self, share: f64, length: Seconds) -> Self {
        self.kick = Some((kn_math::det::clamp(share, self.start, 0.99), length.value()));
        self
    }

    /// The same, ramping down over `length` when it is stopped.
    #[must_use]
    pub const fn with_soft_stop(mut self, length: Seconds) -> Self {
        self.down = length.value();
        self
    }

    /// Starts its ramp, after its kick if it has one.
    pub fn start(&mut self) {
        self.running = true;
        self.stopping = None;
        self.elapsed = Seconds::ZERO;
        self.alpha = self.kick.map_or(self.start, |(share, _)| share);
        self.bypassed = false;
        // Not yet fired: the first step reads the motor through a near-blocking reactance.
        self.reactance = [BLOCKING; 3];
    }

    /// Stops: the bypass opens and the thyristors block, at once or, with a soft stop, at the end of its ramp down. The ramp
    /// goes down from where its voltage stands, so a start broken off half-way does not first go up to the whole of it.
    pub fn stop(&mut self) {
        if self.down > 0.0 && self.running {
            let gone = (1.0 - self.alpha) / kn_math::det::max(1.0 - self.start, 1e-9);
            self.stopping.get_or_insert(self.down * kn_math::det::clamp(gone, 0.0, 1.0));
        } else {
            self.running = false;
        }
        self.bypassed = false;
    }

    /// Blocks at once, soft stop or not: its own trip.
    pub const fn cut(&mut self) {
        (self.running, self.bypassed) = (false, false);
    }

    /// Whether its thyristors fire or its bypass is closed.
    #[must_use]
    pub const fn running(&self) -> bool {
        self.running
    }

    /// Whether its bypass has closed.
    #[must_use]
    pub fn bypassed(&self) -> bool {
        self.bypassed
    }

    /// The voltage fraction it asks for now.
    #[must_use]
    pub fn alpha(&self) -> f64 {
        self.alpha
    }

    /// The motor's line-to-line voltage over the line's at the last commit (phases A and B).
    #[must_use]
    pub fn ratio(&self) -> f64 {
        self.ratio
    }

    /// The current in each line (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// The thyristors' conduction loss at the last commit.
    #[must_use]
    pub fn loss(&self) -> Watts {
        Watts::new(self.loss)
    }

    /// The line-to-line voltage the motor sees at its present fraction of `line`.
    #[must_use]
    pub fn motor_voltage(&self, line: Volts) -> Volts {
        Volts::new(line.value() * self.ratio)
    }

    fn admittance(&self, k: usize) -> Complex {
        if !self.running {
            return Complex::ZERO;
        }
        if self.bypassed {
            return Complex::real(1.0 / BYPASS);
        }
        let x = kn_math::det::max(self.reactance.get(k).copied().unwrap_or(0.0), BYPASS);
        Complex::ONE / Complex::new(BYPASS, x)
    }

    /// The fraction the ramp asks for after `elapsed`, held under the current limit.
    fn command(&self, line_current: f64) -> f64 {
        if let Some(t) = self.stopping {
            return 1.0 - (1.0 - self.start) * t / kn_math::det::max(self.down, 1e-9);
        }
        let mut t = self.elapsed.value();
        if let Some((share, length)) = self.kick {
            if t < length {
                return share;
            }
            t -= length;
        }
        let t = t / kn_math::det::max(self.ramp.value(), 1e-9);
        let ramp = kn_math::det::min(self.start + (1.0 - self.start) * t, 1.0);
        match self.limit {
            Some(limit) if line_current > 0.0 => {
                kn_math::det::max(kn_math::det::min(ramp, self.alpha * limit.value() / line_current), 0.5 * self.start)
            }
            _ => ramp,
        }
    }
}

/// The line-to-line voltage `v_a − v_b` of a three-terminal set starting at `first`.
fn line_line(v: &[Complex], first: usize) -> Complex {
    at(v, first) - at(v, first + 1)
}

impl Element<Complex> for SoftStarter {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        for k in 0..3 {
            let y = self.admittance(k);
            between(flows, jac, 6, (k, k + 3), (at(v, k) - at(v, k + 3)) * y, y);
        }
    }

    // Exact latency is not claimed: its controller moves its reactances at every commit while it ramps.

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let mut worst = 0.0_f64;
        for k in 0..3 {
            let i = (at(v, k) - at(v, k + 3)) * self.admittance(k);
            worst = kn_math::det::max(worst, i.abs());
            if let Some(c) = self.currents.get_mut(k) {
                *c = i;
            }
        }
        let line = line_line(v, 0).abs();
        self.ratio = if line > 0.0 { line_line(v, 3).abs() / line } else { 0.0 };
        self.loss = if self.running && !self.bypassed {
            self.currents.iter().map(|i| THRESHOLD * MEAN_PER_RMS * i.abs()).sum()
        } else {
            0.0
        };
        if !self.running || self.bypassed {
            return;
        }
        self.elapsed = Seconds::new(self.elapsed.value() + ctx.dt.value());
        if let Some(t) = &mut self.stopping {
            *t += ctx.dt.value();
            if *t >= self.down {
                self.running = false;
                self.stopping = None;
                return;
            }
        }
        self.alpha = self.command(worst);
        if self.alpha >= 1.0 && self.stopping.is_none() && !self.bypass_dead {
            self.bypassed = true;
            return;
        }
        // Each line's reactance for the motor's impedance now (its terminal to earth over its current).
        for k in 0..3 {
            let (u, i) = (at(v, k + 3), self.currents.get(k).copied().unwrap_or(Complex::ZERO));
            if let Some(x) = self.reactance.get_mut(k) {
                *x = series_for(u, i, self.alpha, *x);
            }
        }
    }
}

/// The series reactance that puts `α` of the line's voltage across a load drawing `i` at `u`: `−X + √(|Z|²/α² − R²)`,
/// or `previous` where the load cannot be read (no current yet).
fn series_for(u: Complex, i: Complex, alpha: f64, previous: f64) -> f64 {
    if i.abs() < 1e-9 || u.abs() < 1e-9 {
        return previous;
    }
    let z = u / i;
    let inside = z.norm_sqr() / (alpha * alpha) - z.re * z.re;
    kn_math::det::max(-z.im + kn_math::det::sqrt(kn_math::det::max(inside, 0.0)), 0.0)
}
