//! A spinning permanent-magnet machine whose inverter is not driving it (`machines-electric.md` §5.1): its magnets still make
//! a voltage, and what they drive through the inverter brakes the shaft.
//!
//! - **Every device off.** The six diodes left across the devices rectify the machine's voltage into the link once it is high enough
//!   (Jahns & Caliskan, "Uncontrolled generator operation of interior PM synchronous machines following high-speed inverter
//!   shutdown", *IEEE Trans. Ind. Appl.* 35(6), 1999). While they conduct, each line sits at one rail or the other for half a
//!   cycle, so the phase voltage is six steps whose fundamental is `V = (2/π)(V_dc + 2 V_knee)`, with the current out of the
//!   machine: the bridge looks to it like a resistor. The current's size is the circuit's own, run beforehand (`bridge`), against
//!   `W = V + R I`, `R` the stator's and one device's resistance; its two parts are the machine's equations' for that size,
//!   `i_d = −X_q I² / S`, `i_q = −W I / S`, `S = √(W² + X_q² I²)`; and the link takes `I_dc = 3 I / π`.
//! - **Shorted.** The three devices of one rail all on, as a drive that finds its link too high turns them, or fused: the
//!   machine's terminals are joined, and its steady current is `i_d = −X_q E / D`, `i_q = −R E / D` with `D = R² + X_d X_q`. At speed
//!   it is `ψ / L_d` whatever the speed and brakes little; at a walk it brakes hardest.

mod bridge;

use self::bridge::{STARTS, share};
use super::{PmsmParams, Point};

/// The share of the link's voltage that six-step conduction puts on a phase, peak: `2/π`.
const SIX_STEP: f64 = 2.0 / core::f64::consts::PI;
/// The bridge's mean current a phase ampere, peak: `3/π`.
pub(super) const BRIDGE: f64 = 3.0 / core::f64::consts::PI;
/// Bisections: 60 reach the last bit of a double from any of these intervals.
const HALVINGS: u32 = 60;

/// The machine behind its inverter's diodes at one speed.
pub(super) struct Behind {
    /// The magnets' voltage, phase peak.
    emf: f64,
    /// The reactances along the two axes.
    xd: f64,
    xq: f64,
    /// The stator's resistance and a device's.
    resistance: f64,
    knee: f64,
}

impl Behind {
    /// `params` at electrical speed `we` with magnet flux `psi`, its stator `hot` times as resistive as at 20 °C, behind
    /// devices of `knee` and `on` resistance.
    pub(super) fn new(params: &PmsmParams, we: f64, psi: f64, hot: f64, (knee, on): (f64, f64)) -> Self {
        let we = we.abs();
        Self {
            emf: we * psi,
            xd: we * params.ld.value(),
            xq: we * params.lq.value(),
            resistance: params.rs.value() * hot + on,
            knee,
        }
    }

    /// The phase voltage the diodes hold on a link at `vdc`.
    pub(super) fn held(&self, vdc: f64) -> f64 {
        SIX_STEP * (vdc + 2.0 * self.knee)
    }

    /// The phase current into a link at `vdc`, or none. Not yet `running`, it starts only where the magnets' voltage is well over
    /// what the diodes need.
    pub(super) fn current(&self, vdc: f64, running: bool) -> f64 {
        let v = self.held(vdc);
        if self.emf <= 0.0 || self.xd <= 0.0 || (!running && v >= STARTS * self.emf) {
            return 0.0;
        }
        let shorted = self.emf / self.xd;
        // The resistance's drop adds to the bridge's voltage, so the current found falls as the current put in rises.
        let (mut lo, mut hi) = (0.0, shorted);
        for _ in 0..HALVINGS {
            let mid = 0.5 * (lo + hi);
            if shorted * share(self.xq / self.xd, (v + self.resistance * mid) / self.emf) > mid {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    /// Current `i` into the bridge in the rotor's frame, for a shaft turning forwards.
    pub(super) fn point(&self, vdc: f64, i: f64) -> Point {
        let w = self.held(vdc) + self.resistance * i;
        let across = self.xq * i;
        let size = kn_math::det::sqrt(w * w + across * across);
        if size <= 0.0 { Point::default() } else { Point { id: -i * across / size, iq: -i * w / size } }
    }

    /// The power current `i` takes off the shaft against a link at `vdc`: the bridge's and the copper's.
    pub(super) fn shaft(&self, vdc: f64, i: f64) -> f64 {
        1.5 * i * (self.held(vdc) + self.resistance * i)
    }

    /// What of it is lost in the copper and the diodes.
    pub(super) fn lost(&self, i: f64) -> f64 {
        1.5 * i * (SIX_STEP * 2.0 * self.knee + self.resistance * i)
    }

    /// The steady current with the terminals joined, for a shaft turning forwards.
    pub(super) fn shorted(&self) -> Point {
        let d = self.resistance * self.resistance + self.xd * self.xq;
        if d <= 0.0 {
            return Point::default();
        }
        Point { id: -self.xq * self.emf / d, iq: -self.resistance * self.emf / d }
    }
}

#[cfg(test)]
mod tests;
