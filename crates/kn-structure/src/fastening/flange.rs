//! A bolted pipe flange and when it leaks (`damage-wear-structure.md` §4.1 item 2): its bolts press a gasket, the fluid's
//! pressure on the bore and whatever pulls and bends the pipe take from that, and it weeps where what is left is no longer
//! some times the pressure.
//!
//! ```text
//! left on the gasket   σ(φ) = [n F_M − (1 − Φ)(¼ π G² p + N + 4 M cos φ / G)] / (π G w)
//! tight                σ ≥ m p                  (ASME BPVC VIII-1, Appendix 2, eq. (1): W_m1 = ¼ π G² p + π G w m p)
//! open                 u = r (1 − σ / m p) while it still presses, and where it does not, what its bolts stretch besides
//! ```
//!
//! `G` is the gasket's mean diameter and `w` its effective width (the code's `2b`), `m` its factor (table 2-5.1: 2.0 a compressed
//! fibre sheet, 3.0 a spiral-wound one). The roughness `r` that a slack gasket weeps through is an estimate.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons, NewtonsPerMeter, Pascals, SquareMeters};

use super::Clamp;

/// How open a gasket that only just touches is, m (estimate).
const ROUGH: f64 = 5e-6;
/// The points round it that its opening is summed at.
const ROUND: u32 = 24;

/// A bolted flange with its gasket.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flange {
    /// One of its bolts, as it is tightened.
    pub clamp: Clamp,
    /// How many there are.
    pub bolts: u32,
    /// The joint's load factor `Φ_n`.
    pub load_factor: f64,
    /// A bolt's stiffness over its clamped length, `E A_s / l`.
    pub stretch: NewtonsPerMeter,
    /// The gasket's mean diameter `G`, and its effective width `w`.
    pub gasket: (Meters, Meters),
    /// The gasket's factor `m`.
    pub factor: f64,
}

/// What pulls at a flange beside the pressure in it: along the pipe, and bending it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pulls {
    /// The pull along the pipe, tension positive.
    pub along: Newtons,
    /// The bending moment.
    pub bending: NewtonMeters,
}

impl Flange {
    /// The pressure's end force on it.
    fn end(&self, pressure: Pascals) -> f64 {
        let g = self.gasket.0.value();
        0.25 * PI * g * g * pressure.value().max(0.0)
    }

    /// What the worst bolt takes of the load from outside.
    #[must_use]
    pub fn worst(&self, pressure: Pascals, pulls: &Pulls) -> Newtons {
        let bent = 4.0 * pulls.bending.value().abs() / self.gasket.0.value();
        Newtons::new((self.end(pressure) + pulls.along.value() + bent) / f64::from(self.bolts.max(1)))
    }

    /// Whether its worst bolt breaks.
    #[must_use]
    pub fn breaks(&self, pressure: Pascals, pulls: &Pulls) -> bool {
        self.clamp.bolt_force(self.worst(pressure, pulls), self.load_factor) >= self.clamp.tensile_break()
    }

    /// How much of it stands open: none while its gasket is pressed hard enough all round.
    #[must_use]
    pub fn open(&self, pressure: Pascals, pulls: &Pulls) -> SquareMeters {
        let ((g, w), n) = ((self.gasket.0.value(), self.gasket.1.value()), f64::from(self.bolts.max(1)));
        let needs = self.factor * pressure.value();
        if needs <= 0.0 {
            return SquareMeters::ZERO;
        }
        let rest = 1.0 - self.load_factor;
        let even = self.end(pressure) + pulls.along.value();
        let bent = 4.0 * pulls.bending.value().abs() / g;
        let step = 2.0 * PI / f64::from(ROUND);
        let gap = |k: u32| {
            let left = n * self.clamp.preload.value() - rest * (even + bent * det::cos(step * f64::from(k)));
            let pressed = (left / (PI * g * w) / needs).clamp(0.0, 1.0);
            ROUGH * (1.0 - pressed) + (-left).max(0.0) / (rest.max(1e-3) * n * self.stretch.value().max(1.0))
        };
        SquareMeters::new((0..ROUND).map(gap).sum::<f64>() * step * 0.5 * g)
    }
}

#[cfg(test)]
mod tests {
    use super::super::Bolt;
    use super::*;

    /// A DN 100 PN 16 flange: eight M16 of class 8.8 at 35 kN each on a fibre gasket 138 mm across and 12 mm wide in effect.
    fn dn100() -> Flange {
        let bolt = Bolt {
            pitch: Meters::new(2e-3),
            pitch_diameter: Meters::new(14.701e-3),
            stress_area: SquareMeters::new(157e-6),
            head_radius: Meters::new(10.4e-3),
            thread_friction: 0.14,
            head_friction: 0.14,
            ultimate: Pascals::new(800e6),
            shear_factor: 0.6,
        };
        Flange {
            clamp: Clamp { bolt, preload: Newtons::new(35e3), faying_friction: 0.2, surfaces: 1 },
            bolts: 8,
            load_factor: 0.0,
            stretch: NewtonsPerMeter::new(210e9 * 157e-6 / 0.05),
            gasket: (Meters::new(0.138), Meters::new(0.012)),
            factor: 2.0,
        }
    }

    /// It is tight to the pressure at which the code's operating bolt load is the bolts' own: 280 kN over ¼πG² + πGwm.
    /// At four fifths of its preload it weeps a fifth sooner. Past the pressure that lifts it off, its bolts' stretch opens it.
    #[test]
    fn it_weeps_at_the_codes_bolt_load() {
        let f = dn100();
        let (g, w) = (0.138, 0.012);
        let holds = 280e3 / (PI / 4.0 * g * g + PI * g * w * 2.0);
        let none = Pulls::default();
        assert!((holds / 1e5 - 110.4).abs() < 0.5, "{} bar", holds / 1e5);
        assert!(f.open(Pascals::new(0.999 * holds), &none) == SquareMeters::ZERO);
        assert!(f.open(Pascals::new(1.01 * holds), &none).value() > 0.0);
        let mut slack = f;
        slack.clamp.preload = Newtons::new(28e3);
        assert!(slack.open(Pascals::new(0.79 * holds), &none) == SquareMeters::ZERO);
        assert!(slack.open(Pascals::new(0.81 * holds), &none).value() > 0.0);
        // 220 bar pulls with 329 kN, 49 past the bolts' preload.
        let lifted = f.open(Pascals::new(220e5), &none).value() / (PI * g);
        let by_hand = ROUGH + (PI / 4.0 * g * g * 220e5 - 280e3) / (8.0 * 210e9 * 157e-6 / 0.05);
        assert!((lifted / by_hand - 1.0).abs() < 1e-9, "{lifted} {by_hand}");
        assert!(!f.breaks(Pascals::new(220e5), &none) && f.breaks(Pascals::new(680e5), &none));
    }

    /// Bent, it opens on one side only: at ten bar with 9 kN·m on it, 261 kN of pull at its worst point against the 280 less the
    /// pressure's 15, less than half its round weeps, and a push along the pipe shuts it.
    #[test]
    fn a_bent_flange_weeps_on_one_side() {
        let (f, p) = (dn100(), Pascals::new(10e5));
        let bent = Pulls { bending: NewtonMeters::new(9e3), ..Pulls::default() };
        let all_round = PI * 0.138 * ROUGH;
        let open = f.open(p, &bent).value();
        assert!(open > 0.0 && open < 0.5 * all_round, "{open}");
        assert!(f.open(p, &Pulls { along: Newtons::new(-30e3), ..bent }) == SquareMeters::ZERO);
    }
}
