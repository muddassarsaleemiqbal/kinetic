//! A semiconductor diode by Shockley's law, `I = I_s (e^{V / n V_T} − 1)` (Sedra & Smith, *Microelectronic
//! Circuits*, 7th ed., section 4.2), with `V_T = k T / q` at 300 K. Past a forward current of 10 kA its law goes on
//! along its tangent, so Newton's method can never ask the exponential for a value it cannot hold (the limiting of
//! Nagel, *SPICE2*, UCB/ERL M520, 1975, section 4.4, done in the element).

use kn_units::{Amps, Volts};

use kn_net_core::stamp::{at, line, whole};
use kn_net_core::{Branch, Ctx, Element, Limit, Line, Node};

/// The thermal voltage at 300 K, `k T / q`, V (CODATA 2018 constants).
const THERMAL: f64 = 1.380_649e-23 * 300.0 / 1.602_176_634e-19;
/// The forward current past which the law is continued along its tangent, A.
const LINEAR_ABOVE: f64 = 1e4;

/// A diode. Terminals: anode, cathode.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Diode {
    terminals: [Node; 2],
    saturation: f64,
    /// `n V_T`, V.
    slope_voltage: f64,
    /// Where the law turns to its tangent, V.
    knee: f64,
    current: Amps,
    voltage: Volts,
}

impl Diode {
    /// A diode with saturation current `saturation` and ideality factor `ideality`.
    #[must_use]
    pub fn new(anode: Node, cathode: Node, saturation: Amps, ideality: f64) -> Self {
        let slope_voltage = ideality * THERMAL;
        let is = saturation.value();
        let knee = slope_voltage * libm::log(LINEAR_ABOVE / is + 1.0);
        Self {
            terminals: [anode, cathode],
            saturation: is,
            slope_voltage,
            knee,
            current: Amps::ZERO,
            voltage: Volts::ZERO,
        }
    }

    /// A 1 A silicon rectifier: `I_s` = 1 nA, `n` = 1.5, about 0.80 V forward at 1 A (the 0.8–1.1 V that 1 A
    /// silicon rectifiers' data sheets give).
    #[must_use]
    pub fn rectifier(anode: Node, cathode: Node) -> Self {
        Self::new(anode, cathode, Amps::new(1e-9), 1.5)
    }

    fn law(&self, v: f64) -> (f64, f64) {
        if v > self.knee {
            let e = libm::exp(self.knee / self.slope_voltage);
            let g = self.saturation * e / self.slope_voltage;
            (self.saturation * (e - 1.0) + g * (v - self.knee), g)
        } else {
            let e = libm::exp(v / self.slope_voltage);
            (self.saturation * (e - 1.0), self.saturation * e / self.slope_voltage)
        }
    }

    /// SPICE's junction limit (`pnjlim`, Nagel 1975, section 4.4): above the critical voltage
    /// `n V_T ln(n V_T / (√2 I_s))`, where the exponential's curvature turns large, a forward step of more than
    /// `2 n V_T` from the last iterate's voltage `old` is cut to the logarithm of where the current would go.
    ///
    /// A falling step from the exponential's steep part is moved to where the law's current equals the tangent's
    /// at `new` (the current limiting of Colon and Nagel, SPICE2, section 4.4): on its tangent alone a junction
    /// left floating behind a switch just opened came down by only `n V_T` an iteration, 22 iterations from 0.84 V.
    fn limited(&self, new: f64, old: f64) -> f64 {
        let vt = self.slope_voltage;
        let critical = vt * libm::log(vt / (core::f64::consts::SQRT_2 * self.saturation));
        if new < old && old > critical {
            let (i, g) = self.law(old);
            let along = i + g * (new - old);
            // A tangent that reverses the current turns the junction off: from zero, a junction that does conduct
            // is brought back up by the forward limit below.
            return if along > 0.0 { vt * libm::log(1.0 + along / self.saturation) } else { new.min(0.0) };
        }
        if new <= critical || (new - old).abs() <= 2.0 * vt {
            return new;
        }
        let limited = if old > 0.0 {
            let arg = 1.0 + (new - old) / vt;
            if arg > 0.0 { old + vt * libm::log(arg) } else { critical }
        } else {
            vt * libm::log(new / vt)
        };
        // A junction coming on from below the critical voltage goes at least to it, as SPICE starts every junction
        // there (`vcrit`, its MODEINITJCT state; Nagel 1975, section 4.4): its current there is only `n V_T / √2`,
        // where the exponential first turns steep, so the step cannot overshoot. From off, the logarithm alone
        // climbs about 0.2 V an iteration, and a lamp behind a rectifier took four iterations to reach 0.8 V each
        // time its switch closed.
        if old < critical { kn_math::det::max(limited, critical) } else { limited }
    }

    /// The current, anode to cathode, at the last commit.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The voltage across it, anode over cathode, at the last commit.
    #[must_use]
    pub fn voltage(&self) -> Volts {
        self.voltage
    }
}

impl Element<f64> for Diode {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn limiting(&self) -> Limit {
        Limit::Junction
    }

    fn limit(&self, prev: &[f64], v: &mut [f64]) {
        let (new, old) = (at(v, 0) - at(v, 1), at(prev, 0) - at(prev, 1));
        let limited = self.limited(new, old);
        if let Some(a) = v.first_mut() {
            *a += limited - new;
        }
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        // A conductance of 1e-12 S across it, as every real junction leaks, keeps a reversed diode's node solvable.
        let d = at(v, 0) - at(v, 1);
        let (i, g) = self.law(d);
        lines[0] = line(i + 1e-12 * d, g + 1e-12);
        true
    }

    // Its commit is a function of its potentials alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let d = at(v, 0) - at(v, 1);
        self.voltage = Volts::new(d);
        self.current = Amps::new(self.law(d).0 + 1e-12 * d);
    }
}
