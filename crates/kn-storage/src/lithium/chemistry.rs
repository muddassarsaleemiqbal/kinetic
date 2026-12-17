//! The lithium-ion chemistries' cells: NMC (and NCA), LFP and LTO, after `machines-storage.md` §2.2's table.
//!
//! Their voltage windows and `R_0` per amp-hour are the design's table. Their open-circuit curves have the published
//! shapes (NMC's slope, LFP's flat plateau, LTO's low plateau) but **no tabulated source in hand**: each point is an
//! estimate, as are the RC pairs, the hysteresis and the activation energies (`docs/decisions.md` §185).

use kn_units::{Coulombs, Ohms, Seconds, Volts};

use crate::cell::{CellSpec, Chemistry, Ocv, POINTS};

/// NMC's open-circuit voltage, 0 to 100 % in 5 % steps (estimate).
const NMC: [f64; POINTS] = [
    3.00, 3.30, 3.45, 3.52, 3.57, 3.61, 3.64, 3.66, 3.68, 3.71, 3.74, 3.77, 3.81, 3.85, 3.89, 3.93, 3.97, 4.02, 4.07,
    4.12, 4.18,
];

/// LFP's (estimate): a steep start, a plateau from 3.20 to 3.34 V, and a steep finish.
const LFP: [f64; POINTS] = [
    2.90, 3.10, 3.20, 3.23, 3.25, 3.26, 3.27, 3.28, 3.285, 3.29, 3.295, 3.30, 3.305, 3.31, 3.32, 3.325, 3.33, 3.335,
    3.34, 3.36, 3.45,
];

/// LTO's (estimate).
const LTO: [f64; POINTS] = [
    1.80, 2.05, 2.15, 2.20, 2.23, 2.25, 2.27, 2.29, 2.31, 2.33, 2.35, 2.37, 2.39, 2.41, 2.43, 2.46, 2.49, 2.53, 2.58,
    2.64, 2.70,
];

/// What one chemistry's cells share: its curve, entropic coefficient (V/K), `R_0` times amp-hours (Ω·Ah), hysteresis
/// (V) and window (V).
struct Kind {
    chemistry: Chemistry,
    ocv: [f64; POINTS],
    entropic: f64,
    r0_ah: f64,
    hysteresis: f64,
    window: (f64, f64),
}

/// The design's table and the estimates.
const fn kind(chemistry: Chemistry) -> Kind {
    match chemistry {
        Chemistry::Lfp => {
            Kind { chemistry, ocv: LFP, entropic: -0.05e-3, r0_ah: 0.035, hysteresis: 0.015, window: (2.50, 3.65) }
        }
        Chemistry::Lto => {
            Kind { chemistry, ocv: LTO, entropic: 0.05e-3, r0_ah: 0.025, hysteresis: 0.003, window: (1.50, 2.80) }
        }
        Chemistry::Nmc | Chemistry::LeadAcid => Kind {
            chemistry: Chemistry::Nmc,
            ocv: NMC,
            entropic: 0.1e-3,
            r0_ah: 0.040,
            hysteresis: 0.005,
            window: (2.80, 4.20),
        },
    }
}

/// `E_a / R_u` of a lithium-ion cell's resistances, K (estimate: `R_0` about 2.4 times at 0 °C).
const ACTIVATION: f64 = 3500.0;

/// A lithium-ion cell (one series group) of `chemistry` (lead-acid gives NMC; use `lead_acid::cell`) holding `amp_hours`
/// at 25 °C.
#[must_use]
pub fn cell(chemistry: Chemistry, amp_hours: f64) -> CellSpec {
    let k = kind(chemistry);
    let r0 = k.r0_ah / amp_hours;
    CellSpec {
        chemistry: k.chemistry,
        capacity: Coulombs::from_amp_hours(amp_hours),
        ocv: Ocv::new(k.ocv, k.entropic),
        r0: Ohms::new(r0),
        r1: Ohms::new(0.5 * r0),
        tau1: Seconds::new(10.0),
        r2: Ohms::new(0.4 * r0),
        tau2: Seconds::new(200.0),
        activation: ACTIVATION,
        hysteresis: Volts::new(k.hysteresis),
        hysteresis_rate: 30.0,
        charge_efficiency: 0.995,
        self_discharge: 0.02 / (30.0 * 86_400.0),
        window: (Volts::new(k.window.0), Volts::new(k.window.1)),
        wells: None,
    }
}

/// The voltage by which ageing reads a cell's stress at state of charge `z`: NMC's curve, linear between its points,
/// whatever the chemistry (`lithium::ageing`).
#[must_use]
pub fn stress(z: f64) -> f64 {
    let mut x = kn_math::det::clamp(z, 0.0, 1.0) * 20.0;
    let mut v = NMC[0];
    for (lo, hi) in NMC.iter().zip(NMC.iter().skip(1)) {
        v = lo + kn_math::det::min(x, 1.0) * (hi - lo);
        if x <= 1.0 {
            break;
        }
        x -= 1.0;
    }
    v
}
