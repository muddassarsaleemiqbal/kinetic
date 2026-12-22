//! What loose dug soil does on steel by how wet it is (`terrain.md` §3.6, §4.2 A): how hard it clings, and how steep it lies.

use kn_units::{Pascals, Radians};

use crate::SoilKind;

use super::moisture::sticks;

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
    Pascals::new(kind.params().adhesion.value() * TOUCHING * stickiness(saturation))
}

/// The share of its greatest adhesion a soil has at `saturation`: none in dry clods, all of it where it is stickiest, and little
/// in a slurry.
///
/// R. A. Birch, E. I. Ekwue and C. J. Phillip ("Soil-metal sliding resistance forces of some Trinidadian soils at high water
/// contents", *West Indian J. Engineering* 38(2):52–58, 2016, table 2) slid
/// a clay on metal at 15, 20, 25 and 30 % water: 0.22, 1.8, 3.1 and 5.7 kPa, 4 to 100 % of the last. In the 51 % pores of so
/// lightly tamped a clay those are saturations of 0.38 to 0.76, where this gives 8, 41, 71 and 100 %.
fn stickiness(saturation: f64) -> f64 {
    let s = if saturation.is_finite() { saturation.clamp(0.0, 1.0) } else { 0.0 };
    if s <= STICKIEST {
        ((s - STARTS) / (STICKIEST - STARTS)).max(0.0)
    } else {
        1.0 - (1.0 - SLURRY) * (s - STICKIEST) / (1.0 - STICKIEST)
    }
}

/// The adhesion of bank soil of `kind` at `saturation` to the steel cutting or gripping it: its own, which is that of its
/// stickiest state, by [`stickiness`]. Ground that keeps no count of its water (a saturation of nothing) is as its table's row has it.
#[must_use]
pub fn adhesion(kind: SoilKind, saturation: f64) -> Pascals {
    let own = kind.params().adhesion;
    if saturation > 0.0 { own * stickiness(saturation) } else { own }
}

/// The angle damp sand and gravel lie at, the water between their grains pulling them together, and the one they lie at with all their
/// pores full: sand's 45° wet and 15 to 30° water filled, against 34° dry (T. J. Glover, *Pocket Ref*, 1995). A few hundredths of the pores
/// is water enough (D. J. Hornbaker et al., "What keeps sandcastles standing?", *Nature* 387:765, 1997).
const DAMP: f64 = 45.0 * core::f64::consts::PI / 180.0;
const FILLED: f64 = 22.0 * core::f64::consts::PI / 180.0;
const DAMPENS: f64 = 0.05;

/// The angle loose `kind` lies at, at `saturation`: its own, falling toward a slurry's as a cohesive one soaks, or steeper for damp sand,
/// which runs when it is full.
#[must_use]
pub fn repose(kind: SoilKind, saturation: f64) -> Radians {
    let soil = kind.params();
    let own = soil.repose.value();
    if matches!(kind, SoilKind::Sand | SoilKind::Gravel) && saturation > 0.0 {
        let damp = own + (DAMP.max(own) - own) * (saturation / DAMPENS).min(1.0);
        let full = ((saturation - RUNS) / (1.0 - RUNS)).clamp(0.0, 1.0);
        return Radians::new(damp + (FILLED - damp) * full);
    }
    let runs = matches!(kind, SoilKind::Clay | SoilKind::Loam | SoilKind::Silt);
    let soaked = if runs { ((saturation - RUNS) / (1.0 - RUNS)).clamp(0.0, 1.0) } else { 0.0 };
    Radians::new(own + (RUNNING - own) * soaked)
}

/// Whether `kind` at `saturation`, `own` strong within itself (cohesion and friction), slides over steel that holds it by `steel`
/// (adhesion and friction) under `pressure`: its hold on the steel is less than its own strength, and it is not clay in the state that
/// sticks to steel harder than to itself ([`sticks`]). Where it does not slide it stays on, and soil shears over soil.
///
/// The two holds are those P. C. J. Payne and E. R. Fountaine weigh against each other ("The mechanism of scouring for cultivation
/// implements", 1954).
#[must_use]
pub fn scours(
    (kind, saturation): (SoilKind, f64),
    own: (Pascals, Radians),
    steel: (Pascals, Radians),
    pressure: Pascals,
) -> bool {
    let hold = |(c, angle): (Pascals, Radians)| c.value() + pressure.value().max(0.0) * libm::tan(angle.value());
    !sticks(kind, saturation) && hold(steel) < hold(own)
}
