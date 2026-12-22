//! What loose dug soil does on steel by how wet it is (`terrain.md` §3.6, §4.2 A): how hard it clings, and how steep it lies.

use kn_units::{Pascals, Radians};

use crate::SoilKind;

/// Where a cohesive soil starts to cling, where it clings the most, and what share of that is left when it is saturated and
/// slides on its own water (`terrain.md` §3.6: a peak near 0.75, a slurry at 1; the ends are estimates).
const STARTS: f64 = 0.35;
const STICKIEST: f64 = 0.75;
const SLURRY: f64 = 0.3;
/// The share of the steel that loose clods touch. An excavator's rated load falls by 20 to 30 % in adhesive soil (Zhao et al.,
/// *Biomimetics* 9(11):686, 2024, introduction): a quarter of a 1.2 m³ bucket on its 4 m² of inside is a coat 75 mm thick,
/// which weighs what a sixth of clay's 6 kPa holds.
const TOUCHING: f64 = 0.15;
/// The saturation a cohesive soil starts to run at, and the angle it lies at when saturated (`terrain.md` §3.6: 8° to 12°).
const RUNS: f64 = 0.8;
const RUNNING: f64 = 10.0 * core::f64::consts::PI / 180.0;

/// How hard loose `kind` at `saturation` (0 to 1) clings to steel. Nothing without cohesion clings.
#[must_use]
pub fn cling(kind: SoilKind, saturation: f64) -> Pascals {
    let s = if saturation.is_finite() { saturation.clamp(0.0, 1.0) } else { 0.0 };
    let wet = if s <= STICKIEST {
        ((s - STARTS) / (STICKIEST - STARTS)).max(0.0)
    } else {
        1.0 - (1.0 - SLURRY) * (s - STICKIEST) / (1.0 - STICKIEST)
    };
    Pascals::new(kind.params().adhesion.value() * TOUCHING * wet)
}

/// The angle loose `kind` lies at, at `saturation`: its own, falling toward a slurry's as a cohesive one soaks.
#[must_use]
pub fn repose(kind: SoilKind, saturation: f64) -> Radians {
    let soil = kind.params();
    let own = soil.repose.value();
    let runs = matches!(kind, SoilKind::Clay | SoilKind::Loam | SoilKind::Silt);
    let soaked = if runs { ((saturation - RUNS) / (1.0 - RUNS)).clamp(0.0, 1.0) } else { 0.0 };
    Radians::new(own + (RUNNING - own) * soaked)
}
