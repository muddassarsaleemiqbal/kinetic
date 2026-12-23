//! What a stroke that lands near a machine drives round a loop of its wiring (`weather-precip.md` §3.3; IEC 62305-4:2010, annex A).
//!
//! The channel's field H = I / 2π s passes through a loop `long` by `wide` laid towards it. Open, the loop has μ₀ b l dH/dt across its ends, at the steepest of the
//! stroke's rise; shorted, it carries μ₀ b l H / L, whatever the stroke's shape, since what drives the current also holds it back (its §A.5.2).
//! A steel body lets a small share of the field in; a lead slung outside, down a trailer or along a boom, gets it all.
//!
//! Round a control unit's inputs that voltage stands for microseconds. Past what the unit stands, it is dead. A suppressor across them conducts instead: the loop's current runs through
//! it at its clamping voltage for as long as the stroke's tail, and it takes V Q, as a line's arrester does.

use kn_math::det;
use kn_units::{Amps, Henries, Joules, Meters, Volts};

use crate::storm::Stroke;

/// μ₀ / 2π, H/m.
const FIELD: f64 = 2.0e-7;

/// A suppressor across a unit's inputs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Suppressor {
    /// The voltage it holds them to.
    pub clamps: Volts,
    /// The energy it takes without failing.
    pub rated: Joules,
}

/// A loop of wiring from a control unit out to something and back through the machine's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Loom {
    /// How long it is, and how far its wire lies off the frame.
    pub long: Meters,
    /// See [`Loom::long`].
    pub wide: Meters,
    /// Its wire's radius.
    pub wire: Meters,
    /// The share of the field outside that gets to it: 1 for a lead outside the steel.
    pub open: f64,
    /// What its unit's inputs stand for some tens of microseconds.
    pub stands: Volts,
    /// The suppressor across them, if there is one.
    pub guard: Option<Suppressor>,
}

/// What a stroke drove round a loom.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Driven {
    /// Across its open ends.
    pub volts: Volts,
    /// Round it when shorted.
    pub amps: Amps,
    /// What its suppressor took, if that conducted.
    pub took: Option<Joules>,
    /// Whether its unit is dead.
    pub dead: bool,
}

impl Loom {
    /// Its own inductance (IEC 62305-4, equation A.25): that of a rectangle of round wire.
    #[must_use]
    pub fn inductance(&self) -> Henries {
        let [l, b, r] = [self.long, self.wide, self.wire].map(Meters::value);
        let across = det::sqrt(l * l + b * b);
        let side = |l: f64, b: f64| 0.4 * l * det::ln(2.0 * b / r / (1.0 + det::sqrt(1.0 + b * b / (l * l))));
        Henries::new(1.0e-6 * (0.8 * across - 0.8 * (l + b) + side(l, b) + side(b, l)))
    }

    /// `stroke` in the ground `away` from it.
    #[must_use]
    pub fn near(&self, stroke: &Stroke, away: Meters) -> Driven {
        let mutual = FIELD * self.open * self.long.value() * self.wide.value() / away.value();
        let volts = mutual * stroke.steepness();
        let amps = mutual * stroke.peak.value().abs() / self.inductance().value();
        let took = self.guard.filter(|g| volts > g.clamps.value()).map(|g| {
            let charge = amps * stroke.tail().value() / core::f64::consts::LN_2;
            Joules::new(g.clamps.value() * charge)
        });
        let dead = match (self.guard, took) {
            (Some(guard), Some(took)) => took.value() > guard.rated.value(),
            _ => volts > self.stands.value(),
        };
        Driven { volts: Volts::new(volts), amps: Amps::new(amps), took, dead }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A trailer's lead, 12 m long and 0.1 off its frame, of 1 mm wire. By hand: 0.8 (12.0004 − 12.1) = −0.0797, 0.4 × 12 ln(200 / 2.0000) = 22.105 and
    /// 0.04 ln(24,000 / 121.004) = 0.2116: 22.24 µH. 31 kA in the ground 20 m off, rising 11.96 kA/µs, put 1.2 × 2e-7 / 20 = 12 nH × that = 143.5 V across it, and
    /// 12 nH × 31 kA / 22.24 µH = 16.73 A round it. A suppressor of 50 V takes 50 × 16.73 × 50 µs / ln 2 = 60.3 mJ.
    #[test]
    fn a_near_stroke_drives_a_loop_as_the_standard_s_sum_has_it() {
        let m = Meters::new;
        let stands = Volts::new(112.0);
        let bare = Loom { long: m(12.0), wide: m(0.1), wire: m(1e-3), open: 1.0, stands, guard: None };
        let near = |a: f64, b: f64| (a / b - 1.0).abs() < 3e-3;
        assert!(near(bare.inductance().value(), 22.24e-6), "{:?}", bare.inductance());
        let stroke = Stroke { peak: Amps::new(31.0e3), positive: false };
        let got = bare.near(&stroke, m(20.0));
        assert!(near(got.volts.value(), 143.5) && near(got.amps.value(), 16.73) && got.dead, "{got:?}");
        let guard = Some(Suppressor { clamps: Volts::new(50.0), rated: Joules::new(5.0) });
        let kept = Loom { guard, ..bare }.near(&stroke, m(20.0));
        assert!(kept.took.is_some_and(|w| near(w.value(), 60.3e-3)) && !kept.dead, "{kept:?}");
        // Inside a steel cab that lets a twentieth in, nothing.
        assert!(!Loom { open: 0.05, ..bare }.near(&stroke, m(20.0)).dead);
    }
}
