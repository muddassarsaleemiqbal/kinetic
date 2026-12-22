//! A lead-acid cell from what a battery's label states: its 20-hour capacity, its Peukert exponent, and its internal
//! resistance or its cold-cranking current.

use kn_units::{Amps, Coulombs, JoulesPerKelvin, Kilograms, Ohms, Seconds, Volts};

use super::Kibam;
use crate::cell::{Cell, CellSpec, Chemistry, Ocv, POINTS};

/// Rest voltage per cell, empty and full: `SG + 0.84 V` (Linden & Reddy, *Handbook of Batteries*, 3rd ed., §23.3).
const CELL_EMPTY: f64 = 1.94;
const CELL_FULL: f64 = 2.12;

/// The entropic coefficient of a lead-acid cell, V/K (Linden & Reddy §23.3 give +0.2 to +0.4 mV/K; the low end).
const ENTROPIC: f64 = 0.2e-3;

/// `E_a / R_u` of a lead-acid cell's resistance, K: `R_0` 1.9 times at 0 °C (`machines-storage.md` §1.2, after
/// Linden & Reddy §23.4).
const ACTIVATION: f64 = 2100.0;

/// The available well's share and the wells' full charge against the rating (`docs/decisions.md` §182). The share
/// is 0.37 in a 115 Ah battery's fit to its maker's data (Hansen and others, Risø-R-1219, 2000).
const AVAILABLE: f64 = 0.4;
const RATIO: f64 = 1.05;

/// The RC pairs against `R_0`, and their time constants at 25 °C (estimates within `machines-storage.md` §1.1's
/// 1–15 s and 30–300 s).
const R1_SHARE: f64 = 0.25;
const TAU1: f64 = 2.0;
const R2_SHARE: f64 = 0.35;
const TAU2: f64 = 300.0;

/// The charge efficiency of a lead-acid cell (`machines-storage.md` §1.1: 0.85–0.92).
const CHARGE_EFFICIENCY: f64 = 0.90;

/// Self-discharge at 25 °C, a fraction a second: about 3 % a month (an estimate in Linden & Reddy §23.3's range for
/// lead-calcium grids).
const SELF_DISCHARGE: f64 = 0.03 / (30.0 * 86_400.0);

/// The share of a lead-acid battery's 25 °C capacity usable in the cold, `(°C, share)`: IEEE Std 485-2020 Table 1's
/// cell-size factors `1/K_T` from −3.9 °C to 25 °C, and Linden & Reddy §23.4's 50–55 % at −18 °C taken at its middle.
/// The IEEE values are as recalled, not checked against the standard's text (`docs/decisions.md` §183).
fn cold() -> Vec<(f64, f64)> {
    vec![
        (-18.0, 0.525),
        (-3.9, 1.0 / 1.52),
        (-1.1, 1.0 / 1.43),
        (1.7, 1.0 / 1.35),
        (4.4, 1.0 / 1.30),
        (10.0, 1.0 / 1.19),
        (15.6, 1.0 / 1.11),
        (21.1, 1.0 / 1.04),
        (25.0, 1.0),
    ]
}

/// The open-circuit voltage of a lead-acid cell against the available well's charge: linear in the acid's specific
/// gravity. Its knee as the plates' usable acid runs out is the wells' (`Wells::knee`).
fn ocv() -> Ocv {
    let mut v = [0.0; POINTS];
    for (k, slot) in v.iter_mut().enumerate() {
        let z = f64::from(u32::try_from(k).unwrap_or(0)) * 0.05;
        *slot = CELL_EMPTY + (CELL_FULL - CELL_EMPTY) * z;
    }
    Ocv::new(v, ENTROPIC)
}

/// A lead-acid cell of a battery rated `capacity` at its 20-hour rate with Peukert exponent `peukert`, its own
/// series resistance `r0`. `None` if the wells cannot be fitted.
#[must_use]
pub fn cell(capacity: Coulombs, peukert: f64, r0: Ohms) -> Option<CellSpec> {
    let wells = Kibam::fit(AVAILABLE, RATIO, 20.0 * 3600.0, peukert, cold())?;
    Some(CellSpec {
        chemistry: Chemistry::LeadAcid,
        capacity,
        ocv: ocv(),
        r0,
        r1: r0 * R1_SHARE,
        tau1: Seconds::new(TAU1),
        r2: r0 * R2_SHARE,
        tau2: Seconds::new(TAU2),
        activation: ACTIVATION,
        hysteresis: Volts::ZERO,
        hysteresis_rate: 0.0,
        charge_efficiency: CHARGE_EFFICIENCY,
        self_discharge: SELF_DISCHARGE,
        window: (Volts::new(1.75), Volts::new(2.40)),
        wells: Some(wells),
    })
}

/// A flooded lead-acid battery's specific heat, J/(kg K) (Lee et al., "Modeling and Validation of 12V Lead-Acid Battery for
/// Stop-Start Technology", SAE 2017-01-1211).
const SPECIFIC_HEAT: f64 = 1_080.0;

/// The heat each of the six cells of a flooded 12 V battery of `mass` holds.
#[must_use]
pub fn cell_heat(mass: Kilograms) -> JoulesPerKelvin {
    JoulesPerKelvin::new(mass.value() * SPECIFIC_HEAT / 6.0)
}

/// The voltage of `cells` such cells in series after `seconds` at `amps` from full at `celsius`, each warmed by its own heat
/// over its heat capacity `heat`: half a minute is too short for any of it to leave.
fn held(spec: &CellSpec, cells: f64, (amps, seconds): (f64, f64), celsius: f64, heat: f64) -> f64 {
    let mut cell = Cell::new(spec, 273.15 + celsius);
    let dt = seconds / 100.0;
    let mut v = 0.0;
    for _ in 0..100 {
        let step = cell.advance(spec, amps, dt);
        cell.set_temperature(spec, cell.temperature() + step.heat * dt / heat);
        v = step.terminal;
    }
    v * cells
}

/// A lead-acid cell of a 12 V (six-cell) battery rated `capacity` at its 20-hour rate with Peukert exponent
/// `peukert`, whose cold-cranking current is `cca`: by SAE J537's definition, the current a full battery at −18 °C
/// carries for 30 s holding 7.2 V (`docs/decisions.md` §183). Its `R_0` is the one that holds exactly that while the crank's
/// own heat warms its cells, of `heat` each ([`cell_heat`]), as the tested battery's warms (§545).
#[must_use]
pub fn cranking_cell(capacity: Coulombs, peukert: f64, cca: Amps, heat: JoulesPerKelvin) -> Option<CellSpec> {
    let mut spec = cell(capacity, peukert, Ohms::new(1e-3))?;
    let set = |spec: &mut CellSpec, ln_r: f64| {
        let r0 = Ohms::new(kn_math::det::exp(ln_r));
        spec.r0 = r0;
        spec.r1 = r0 * R1_SHARE;
        spec.r2 = r0 * R2_SHARE;
    };
    let (mut lo, mut hi) = (kn_math::det::ln(1e-5), kn_math::det::ln(1e-1));
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        set(&mut spec, mid);
        if held(&spec, 6.0, (cca.value(), 30.0), -18.0, heat.value()) > 7.2 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    set(&mut spec, 0.5 * (lo + hi));
    Some(spec)
}
