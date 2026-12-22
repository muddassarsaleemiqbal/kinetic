//! The aftertreatment: an oxidation catalyst (DOC), a wall-flow particulate filter (DPF) and an SCR catalyst, each a
//! lumped substrate the gas flows through (`machines-engines.md` §4; Heywood 2018, §11.6; Konstandopoulos & Johnson
//! 1989 for the filter's Darcy–Forchheimer pressure drop).
//!
//! ```text
//! DOC:  η = 1 / (1 + exp(−(T − T_lo)/w)),   C dT/dt = ṁ c_p (T_in − T) + η ṁ_HC LHV
//! DPF:  caught = η_trap ṁ_soot,   dm/dt = caught − min(k_p m e^(−E_p/T), ½ ṁ_NOx · 12/92) − k_a x_O₂ m e^(−E_a/T)
//!       Δp = Δp_clean (μ/μ_r)(Q/Q_r) + Δp_load ((m + 0.2 m_ash)/V)(μ/μ_r)(Q/Q_r) + Δp_inertial (ρ/ρ_r)(Q/Q_r)²
//! SCR:  η = η_max s(T − 523 K) (1 − s(T − 773 K)),  none while the DEF is frozen (−11 °C, ISO 22241-1)
//! ```
//!
//! The filter's 97 % trapping is the design's. The light-off at 200 °C, the soot oxidation's activation temperatures
//! (`E_a/R` 18,000 K, about 150 kJ/mol for O₂; `E_p/R` 10,000 K for NO₂-assisted passive regeneration) and their rate
//! constants (an O₂ regeneration halving the load in about 5 minutes at 625 °C, a passive one in about 50 minutes at
//! 375 °C) are **estimates** in the range the literature reports, not a fit; so are the pressure drops (`Dpf::sized`)
//! and the SCR's window. The oil the engine burns leaves a hundredth
//! of itself as ash (the most ACEA E6 and API CK-4 allow), which never burns and, packed at the channels' ends, chokes as a
//! fifth of its weight of soot would (an estimate). Past 1,100 °C, a heavy load burning with too little gas to carry its heat
//! off, the filter cracks and catches nothing. The DEF dose is 2 kg per kg of NOx converted (urea's stoichiometry at 32.5 %).

use kn_math::det;

use super::Emissions;
use crate::gas::{CP_EXHAUST, R};

/// The fuel's heat the DOC releases from unburnt fuel, J/kg.
const LHV: f64 = 42.6e6;
/// DEF freezes, K (−11 °C).
pub const DEF_FREEZES: f64 = 262.15;
/// The reference temperature of the pressure drops, K.
const T_REF: f64 = 700.0;

/// The share of its oil an engine leaves as ash, how its ash chokes beside its soot, and where a filter cracks, K.
const ASH: f64 = 0.01;
const CHOKES: f64 = 0.2;
const CRACKS: f64 = 1373.0;

/// A logistic step of width `w` at zero.
fn step(x: f64, w: f64) -> f64 {
    1.0 / (1.0 + det::exp((-x / w).clamp(-50.0, 50.0)))
}

/// One substrate's temperature after `dt` with `flow` at `t_in` and a heat source `q`, implicit.
fn substrate(t: f64, capacity: f64, flow: f64, t_in: f64, q: f64, dt: f64) -> f64 {
    let g = flow.max(0.0) * CP_EXHAUST;
    (capacity * t + dt * (g * t_in + q)) / (capacity + dt * g)
}

/// An oxidation catalyst.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Doc {
    /// Substrate heat capacity, J/K.
    pub capacity: f64,
    /// Light-off temperature, K.
    pub light_off: f64,
    /// The light-off's width, K.
    pub width: f64,
}

/// A wall-flow particulate filter.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dpf {
    /// Volume, m³.
    pub volume: f64,
    /// Trapping efficiency.
    pub efficiency: f64,
    /// Substrate heat capacity, J/K.
    pub capacity: f64,
    /// The rated volume flow the drops are given at (at 700 K), m³/s.
    pub rated: f64,
    /// The clean filter's viscous drop at rated flow, Pa.
    pub clean: f64,
    /// The soot cake's viscous drop at rated flow per kg/m³ of load, Pa·m³/kg.
    pub loaded: f64,
    /// The inertial (Forchheimer) drop at rated flow, Pa.
    pub inertial: f64,
    /// Passive (NO₂) regeneration's rate constant, 1/s.
    pub passive: f64,
    /// Active (O₂) regeneration's rate constant, 1/s.
    pub active: f64,
}

impl Dpf {
    /// A cordierite filter of `volume` (m³) for an engine of rated exhaust volume flow `rated` (m³/s at 700 K): 97 %
    /// trapping, 1.1 kJ/K per litre, a clean drop of 4 kPa and 2 kPa inertial at rated flow, 1.6 kPa more per g/L of
    /// soot.
    #[must_use]
    pub fn sized(volume: f64, rated: f64) -> Self {
        Self {
            volume,
            efficiency: 0.97,
            capacity: 1.1e6 * volume,
            rated,
            clean: 4e3,
            loaded: 1.6e3,
            inertial: 2e3,
            passive: 1100.0,
            active: 1.1e7,
        }
    }
}

/// An SCR catalyst.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Scr {
    /// Best conversion.
    pub efficiency: f64,
}

/// A line of aftertreatment.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Aftertreatment {
    /// The oxidation catalyst, first.
    pub doc: Option<Doc>,
    /// The particulate filter.
    pub dpf: Option<Dpf>,
    /// The SCR catalyst, last.
    pub scr: Option<Scr>,
    /// The silencer's drop at the filter's rated flow, Pa (inertial).
    pub silencer: f64,
}

/// The aftertreatment's state and its last step's results.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Treated {
    /// DOC substrate, K.
    pub t_doc: f64,
    /// DPF substrate, K.
    pub t_dpf: f64,
    /// Soot held in the filter, kg.
    pub soot: f64,
    /// Ash held in it, kg, which only washing takes out.
    pub ash: f64,
    /// Whether heat has cracked it.
    pub broken: bool,
    /// The gas through it, as a share of its rated flow, and its viscosity over the reference's.
    pub(super) through: [f64; 2],
    /// Soot that reached the filter, kg (cumulative).
    pub soot_in: f64,
    /// Soot that passed it, kg (cumulative).
    pub soot_out: f64,
    /// Soot burnt in it, kg (cumulative).
    pub soot_burnt: f64,
    /// The filter's drop, Pa.
    pub dpf_drop: f64,
    /// Of it, what goes with the flow's square, Pa.
    pub(super) inertial: f64,
    /// The whole line's back pressure, Pa.
    pub back_pressure: f64,
    /// NOx out of the tailpipe, kg/s.
    pub nox: f64,
    /// DEF dosed, kg/s.
    pub def: f64,
}

impl Treated {
    /// Its filter taken out and washed: its soot and its ash gone.
    pub fn wash(&mut self) {
        (self.soot, self.ash) = (0.0, 0.0);
    }

    /// A cold line at `t` (K).
    #[must_use]
    pub fn at(t: f64) -> Self {
        Self { t_doc: t, t_dpf: t, ..Self::default() }
    }
}

impl Aftertreatment {
    /// A line for a diesel whose exhaust at its rating is `rated` (m³/s at 700 K): the catalysts, a filter of 1.8 times the
    /// 6.7 L six's displacement at its 0.9 m³/s, and a silencer, all in proportion (estimates).
    #[must_use]
    pub fn diesel(rated: f64) -> Self {
        let size = rated / 0.9;
        Self {
            doc: Some(Doc { capacity: 4e3 * size, light_off: 473.0, width: 15.0 }),
            dpf: Some(Dpf::sized(0.012 * size, rated)),
            scr: Some(Scr { efficiency: 0.95 }),
            silencer: 3e3,
        }
    }

    /// The share of unburnt fuel its catalyst burns now: none without one.
    pub(super) fn lit(&self, s: &Treated) -> f64 {
        self.doc.map_or(0.0, |doc| step(s.t_doc - doc.light_off, doc.width))
    }

    /// What its filter holds, kg/m³, by the drop over it, as the engine's controller works it out: all of it soot. `None`
    /// under `least` of its rated flow, where the drop says nothing.
    pub(super) fn reads(&self, s: &Treated, least: f64) -> Option<f64> {
        let (f, [q, mu]) = (self.dpf?, s.through);
        (q > least).then(|| ((s.dpf_drop - s.inertial) / (mu * q) - f.clean) / f.loaded)
    }

    /// Steps the line over `dt` with the engine's `e`, the outlet at `p` (Pa) and the DEF at `t_def` (K).
    pub fn step(&self, s: &mut Treated, e: &Emissions, p: f64, t_def: f64, dt: f64) {
        let mut t = e.temperature;
        if let Some(doc) = self.doc {
            let eta = self.lit(s);
            s.t_doc = substrate(s.t_doc, doc.capacity, e.flow, t, eta * e.unburnt * LHV, dt);
            t = s.t_doc;
        }
        let rho = p / (R * t.max(250.0));
        let rho_ref = p / (R * T_REF);
        let mu = det::pow(t.max(250.0) / T_REF, 0.7);
        let mut drop = 0.0;
        let mut rated = 0.0;
        if let Some(f) = self.dpf {
            let caught = if s.broken { 0.0 } else { f.efficiency * e.soot * dt };
            s.ash += ASH * e.blue.max(0.0) * dt;
            // Passive regeneration is held to the NO₂ the DOC makes (half the NOx; C + 2 NO₂ → CO₂ + 2 NO).
            let passive = (f.passive * det::exp(-10_000.0 / s.t_dpf) * s.soot).min(0.5 * e.nox * 12.0 / 92.0);
            let active = f.active * e.oxygen * det::exp(-18_000.0 / s.t_dpf);
            let burnt = (s.soot * (1.0 - 1.0 / (1.0 + dt * active)) + passive * dt).min(s.soot);
            s.soot += caught - burnt;
            s.soot_in += e.soot * dt;
            s.soot_out += e.soot * dt - caught;
            s.soot_burnt += burnt;
            s.t_dpf = substrate(s.t_dpf, f.capacity, e.flow, t, burnt * 32.8e6 / dt.max(1e-9), dt);
            s.broken |= s.t_dpf > CRACKS;
            let q = e.flow.max(0.0) / rho / f.rated;
            s.through = [q, mu];
            s.inertial = f.inertial * rho_ref / rho * q * q;
            s.dpf_drop = (f.clean + f.loaded * (s.soot + CHOKES * s.ash) / f.volume) * mu * q + s.inertial;
            drop += s.dpf_drop;
            t = s.t_dpf;
            rated = f.rated;
        }
        if rated > 0.0 {
            let q = e.flow.max(0.0) / rho / rated;
            drop += self.silencer * rho_ref / rho * q * q;
        }
        s.back_pressure = drop;
        let eta = match self.scr {
            Some(c) if t_def > DEF_FREEZES => c.efficiency * step(t - 523.0, 20.0) * (1.0 - step(t - 773.0, 20.0)),
            _ => 0.0,
        };
        s.nox = e.nox * (1.0 - eta);
        s.def = 2.0 * e.nox * eta;
    }
}
