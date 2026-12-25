//! A petrol engine's catalyst: it burns what the engine left unburnt and takes the oxygen for some of it out of the NOx, all at once, as long
//! as the mixture is neither rich nor lean (Heywood 2018, §11.6.2). `λ` from its engine's sensor decides which half of the work it can do:
//!
//! ```text
//! NOx:     η = η_lit / (1 + exp((λ − 1.010) / 0.004))       a hundredth lean of right it has begun to stop
//! CO, HC:  what of the unburnt fuel there is oxygen for, η_lit of it
//! η_lit  = η_max / (1 + exp(−(T − T_lo) / 15 K))
//! ```
//!
//! **It ages by heat.** Its metals clump together, at the rate the EPA's bench ageing law gives (40 CFR 86.1823-08(d)(3)):
//! `t_e = t exp(R/T_r − R/T)` with `R` = 17,500 K. An hour at 950 °C does as much as three and a half at 850 or three hundred at 600. An aged one lights
//! later and does less. **A dead plug kills it**: the unlit charge, fuel and air, burns in the catalyst and heats it by some 400
//! to 500 K, which at full load ages it out in hours; two dead of four melt its cordierite, and a melted one chokes the pipe.
//!
//! The light-off, how it moves with age and how long it lasts at 850 °C are **estimates** (`docs/decisions.md` §1167).

use kn_math::det;

use super::formation::Emissions;
use crate::gas::CP_EXHAUST;

/// The reactivity in the EPA's ageing law, K, and the heat its hours are told at, K.
const REACTS: (f64, f64) = (17_500.0, 1_123.15);
/// The hours at that heat that age one out (estimate).
const LASTS: f64 = 100.0;
/// Its light-off, K, new and aged out, its width, K, and the most it does, new and aged out.
const LIGHTS: ([f64; 2], f64, [f64; 2]) = ([523.0, 640.0], 15.0, [0.98, 0.70]);
/// Where its NOx conversion falls away as the mixture leans, and how sharply.
const LEAN: (f64, f64) = (1.010, 0.004);
/// Where its cordierite melts, K, and how much of its passage is left then.
const MELTS: (f64, f64) = (1_673.0, 0.15);
/// How long its passages take to even the cylinders' pulses out, s (estimate).
const EVENS: f64 = 0.1;
/// Petrol's heat, J/kg, and the air it needs, kg/kg.
const PETROL: (f64, f64) = (43.0e6, 14.6);

/// A three-way catalyst.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ThreeWay {
    /// Its heat capacity, J/K.
    pub capacity: f64,
    /// The flow it is made for, kg/s, and what it drops then, Pa.
    pub rated: (f64, f64),
    /// Its heat, K.
    pub t: f64,
    /// How far heat has aged it, 0 new to 1 aged out.
    pub aged: f64,
    /// Whether it has melted.
    pub melted: bool,
    /// The share of the NOx, and of the unburnt fuel, that it took over the last step.
    pub takes: [f64; 2],
    /// What it drops now, Pa.
    pub drop: f64,
    /// The unburnt fuel that comes to it, evened out over the engine's cycles, kg/s.
    unburnt: f64,
}

impl ThreeWay {
    /// One for an engine of `litres` whose exhaust at its rating is `rated`, kg/s, at `t`, K: a litre of cordierite for each litre of the
    /// engine, 0.5 kJ/K each with its can, dropping 3 kPa (estimates).
    #[must_use]
    pub const fn sized(litres: f64, rated: f64, t: f64) -> Self {
        Self {
            capacity: 500.0 * litres,
            rated: (rated, 3e3),
            t,
            aged: 0.0,
            melted: false,
            takes: [0.0; 2],
            drop: 0.0,
            unburnt: 0.0,
        }
    }

    /// The share it takes of what it can, at its heat and its age.
    #[must_use]
    pub fn lit(&self) -> f64 {
        let ([new, old], width, [best, worst]) = LIGHTS;
        if self.melted {
            return 0.0;
        }
        let from = new + (old - new) * self.aged;
        (best + (worst - best) * self.aged) / (1.0 + det::exp(((from - self.t) / width).clamp(-50.0, 50.0)))
    }

    /// Steps it over `dt` behind an engine giving `e`; what leaves it.
    pub fn step(&mut self, e: &Emissions, dt: f64) -> Emissions {
        let (lit, flow) = (self.lit(), e.flow.max(0.0));
        let (heat, needs) = PETROL;
        // A rich mixture's excess finds no oxygen here either.
        let excess = flow / (1.0 + needs * e.lambda.max(0.3)) * (1.0 - e.lambda).max(0.0);
        self.unburnt += (e.unburnt - self.unburnt) * dt / (EVENS + dt);
        let burns = lit * (self.unburnt - excess).max(0.0);
        let (at, width) = LEAN;
        let nox = lit / (1.0 + det::exp(((e.lambda - at) / width).clamp(-50.0, 50.0)));
        let carries = flow * CP_EXHAUST;
        self.t =
            (self.capacity * self.t + dt * (carries * e.temperature + burns * heat)) / (self.capacity + dt * carries);
        let (reacts, told) = REACTS;
        let ages = det::exp(reacts / told - reacts / self.t.max(250.0));
        self.aged = (self.aged + dt * ages / (3_600.0 * LASTS)).min(1.0);
        let (melts, left) = MELTS;
        self.melted |= self.t > melts;
        self.takes = [nox, if self.unburnt > 0.0 { burns / self.unburnt } else { 0.0 }];
        let share = flow / self.rated.0.max(1e-9);
        let passes = if self.melted { left } else { 1.0 };
        self.drop = self.rated.1 * share * share / (passes * passes);
        Emissions { temperature: self.t, nox: e.nox * (1.0 - nox), unburnt: self.unburnt - burns, ..*e }
    }
}
