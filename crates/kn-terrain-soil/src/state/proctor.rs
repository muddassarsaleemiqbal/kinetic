//! How dense a load leaves loosened soil, by its moisture (`terrain.md` §3.7): Proctor's curve (Proctor, "Fundamental
//! principles of soil compaction", *Engineering News-Record* 111, 1933; the test is ASTM D698).
//!
//! Each kind's greatest dry density and the water it reaches it with are the middles of the ranges for compacted soils
//! in UFC 3-220-01N, *Geotechnical Engineering Procedures for Foundation Design of Buildings and Structures*, 2005,
//! Table 8-3.1 (after NAVFAC DM 7.02, Table 1), as is what holds the soil together once compacted.
//!
//! - **Wet of the optimum** the water fills the pores and has no time to leave: the soil gets no denser than the share
//!   of its pores that Proctor's optimum itself fills, 85 or 86 % by the table's own numbers, so its density falls as
//!   `1 / (1/G_s + w/S)`, along the zero-air-voids line. Soil already that dense is only shoved about: clay pumps.
//! - **Dry of the optimum** the density falls off in a straight line, by a fifth at no water at all: 95 % of the
//!   greatest, the usual specification, at three quarters of the optimum water (a choice of this design; the table gives
//!   the peak alone).
//! - **Clean sand and gravel**, which the table gives no cohesion, let their water out as they are pressed, and pack about
//!   as well dry as flooded (Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, §6.5): their moisture is not
//!   read.
//! - **The load**: density rises with the logarithm of the pressure (Larson, Gupta and Useche, "Compression of
//!   agricultural soils from eight soil orders", *Soil Sci. Soc. Am. J.* 44, 1980, a straight line from 100 to
//!   1,000 kPa), here from the kind's loose density at [`RESTING`] to Proctor's at [`ROLLED`].

use kn_units::{KilogramsPerCubicMeter, Pascals, Radians};

use super::frost::WATER_DENSITY;
use crate::{Bekker, SoilKind, local_shear};

/// The pressure under which loosened soil lies as loose as it fell: its own weight's under half a metre of it.
const RESTING: Pascals = Pascals::new(10e3);

/// The pressure that rolls soil to Proctor's greatest density: a pneumatic roller's tyres' on the ground, 600 to
/// 700 kPa (Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, §6.7), which bring fill to 95 to 100 % of it.
const ROLLED: Pascals = Pascals::new(650e3);

/// The weight of soil's grains against water's: 2.6 to 2.8 for the common minerals (Das 2010, §2.6), its middle.
const GRAINS: f64 = 2.7;

/// How much of its greatest density soil with no water in it falls short of.
const DRY_LOSS: f64 = 0.2;

/// A kind's compaction by the standard Proctor test, and its strength once compacted there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Proctor {
    /// Its greatest dry density.
    pub dry: KilogramsPerCubicMeter,
    /// The water it reaches it with, by weight of dry soil.
    pub water: f64,
    /// Its cohesion as compacted.
    pub cohesion: Pascals,
    /// Its angle of internal friction as compacted.
    pub friction: Radians,
}

/// How stiff a plate finds loose soil and dense soil against the same soil as it lies in its bank, medium dense: a plate
/// 0.3 m square sinks a metre for 8 to 25 MN/m² on loose sand, 25 to 125 on medium and 125 to 375 on dense (Terzaghi,
/// "Evaluation of coefficients of subgrade reaction", *Géotechnique* 5, 1955; the ranges as Das, *Principles of Foundation
/// Engineering*, gives them), by the ranges' geometric middles.
const LOOSER: f64 = 0.25;
const DENSER: f64 = 3.9;
/// Medium dense soil's modulus of elasticity by those plates ([`packed_modulus`]).
const MEDIUM: Pascals = Pascals::new(18e6);

const fn proctor(dry: f64, water: f64, cohesion: f64, friction: f64) -> Option<Proctor> {
    Some(Proctor {
        dry: KilogramsPerCubicMeter::new(dry),
        water,
        cohesion: Pascals::new(cohesion),
        friction: Radians::new(friction * core::f64::consts::PI / 180.0),
    })
}

impl Proctor {
    /// `kind`'s: well-graded sand (SW) for sand, silt and clay of little plasticity (ML-CL) for loam, lean clay (CL) for
    /// clay, well-graded gravel (GW) for gravel, silt (ML) for silt. The table has none for peat, snow or broken rock.
    #[must_use]
    pub const fn of(kind: SoilKind) -> Option<Self> {
        match kind {
            SoilKind::Sand => proctor(1920.0, 0.125, 0.0, 38.0),
            SoilKind::Loam => proctor(1760.0, 0.17, 65e3, 32.0),
            SoilKind::Clay => proctor(1720.0, 0.18, 86e3, 28.0),
            SoilKind::Gravel => proctor(2080.0, 0.095, 0.0, 38.0),
            SoilKind::Silt => proctor(1720.0, 0.18, 67e3, 32.0),
            SoilKind::Peat | SoilKind::Snow | SoilKind::CrushedRock => None,
        }
    }

    /// The weight of a cubic metre compacted to its greatest, its water with it: what the world's soil, dug and laid with
    /// the water it held, weighs then.
    #[must_use]
    pub fn greatest(&self) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(self.dry.value() * (1.0 + self.water))
    }

    /// The share of the greatest density soil holding `water` (by weight of dry soil) can be brought to.
    fn share(&self, water: f64) -> f64 {
        if self.cohesion.value() <= 0.0 {
            return 1.0;
        }
        let (grains, dry) = (1.0 / (GRAINS * WATER_DENSITY.value()), 1.0 / self.dry.value());
        if water <= self.water {
            return 1.0 - DRY_LOSS * (1.0 - water / self.water);
        }
        // Water per kilogram of soil fills the same share of the pores as at the optimum.
        dry / (grains + (dry - grains) * water / self.water)
    }
}

/// The water by weight of dry soil that loosened `kind` holds at `saturation` of its pores (0 to 1): a cell's moisture
/// is of the pores it has where it was dug. Clay at 0.55 and 0.88 holds 23 and 38 % by it and loam at 0.35 16 %, against
/// the 25, 40 and 15 % of the soils in Wong's Table 2.3 whose saturations those are ([`crate::wetted`]).
fn water(kind: SoilKind, proctor: &Proctor, saturation: f64) -> f64 {
    let loose = kind.params().loose_density.value() / (1.0 + proctor.water);
    let pores = WATER_DENSITY.value() / loose - 1.0 / GRAINS;
    pores.max(0.0) * if saturation.is_finite() { saturation.clamp(0.0, 1.0) } else { 0.0 }
}

/// The density loosened `kind`, its pores filled to `saturation`, is left at under `pressure` once it has yielded all it
/// will: from its loose density, which it never falls under, to Proctor's greatest. A kind with no Proctor data goes to
/// its bank density under any load.
#[must_use]
pub fn compacted(kind: SoilKind, saturation: f64, pressure: Pascals) -> KilogramsPerCubicMeter {
    let soil = kind.params();
    let Some(p) = Proctor::of(kind) else { return soil.bank_density };
    let loose = soil.loose_density.value();
    let most = p.greatest().value() * p.share(water(kind, &p, saturation));
    let over = (pressure.value() / RESTING.value()).max(1.0);
    let load = (libm::log(over) / libm::log(ROLLED.value() / RESTING.value())).min(1.0);
    KilogramsPerCubicMeter::new(loose + (most - loose).max(0.0) * load)
}

/// What `kind` standing at `density` holds together with, its cohesion and friction angle: its bank's up to its bank
/// density, then in a straight line to the table's at Proctor's greatest.
#[must_use]
pub fn packed_strength(kind: SoilKind, density: KilogramsPerCubicMeter) -> (Pascals, Radians) {
    let soil = kind.params();
    let bank = soil.bank_density.value();
    let Some(p) = Proctor::of(kind).filter(|p| p.greatest().value() > bank && density.value() > bank) else {
        return (soil.cohesion, soil.friction);
    };
    let t = ((density.value() - bank) / (p.greatest().value() - bank)).min(1.0);
    let to = |from: f64, to: f64| from + (to - from).max(0.0) * t;
    (
        Pascals::new(to(soil.cohesion.value(), p.cohesion.value())),
        Radians::new(to(soil.friction.value(), p.friction.value())),
    )
}

/// The sinkage law of `kind` standing at `density`, whose bank sinks by `bank`: its moduli fall to a quarter in soil as
/// loose as it falls and rise nearly four times to Proctor's greatest density ([`LOOSER`], [`DENSER`]), in a straight line on
/// their logarithm. The plates were pressed into sand; that loam and clay go as far is this design's estimate. A kind with no
/// Proctor data keeps its bank's.
#[must_use]
pub fn packed_sinkage(kind: SoilKind, density: KilogramsPerCubicMeter, bank: Bekker) -> Bekker {
    let factor = stiffer(kind, density);
    Bekker { n: bank.n, k_c: bank.k_c * factor, k_phi: bank.k_phi * factor }
}

/// The modulus of elasticity of `kind` standing at `density`, from the same plates: Terzaghi's 75 MN/m³ for medium dense sand under
/// a 0.3 m square plate is an elastic half-space's of 18 MPa (`E = k B (1 − ν²) I`, `I` = 0.88, Poisson's ratio 0.3), and it goes
/// with the density as the plates' stiffness does. A kind with no Proctor data keeps its bank's.
#[must_use]
pub fn packed_modulus(kind: SoilKind, density: KilogramsPerCubicMeter) -> Pascals {
    Pascals::new(MEDIUM.value() * stiffer(kind, density))
}

/// How many times as stiff as its bank `kind` stands at `density`.
fn stiffer(kind: SoilKind, density: KilogramsPerCubicMeter) -> f64 {
    let Some(p) = Proctor::of(kind) else { return 1.0 };
    let soil = kind.params();
    let (loose, own, most) = (soil.loose_density.value(), soil.bank_density.value(), p.greatest().value());
    let at = density.value();
    let part = |from: f64, to: f64| if to > from { ((at - from) / (to - from)).clamp(0.0, 1.0) } else { 0.0 };
    if at < own { libm::pow(LOOSER, 1.0 - part(loose, own)) } else { libm::pow(DENSER, part(own, most)) }
}

/// The strength (cohesion and friction angle) that `kind` standing at `density` fails with under a footing, of the `strength` it
/// shears with: Terzaghi's two thirds of it in soil as loose as it falls, which squashes under the footing before a wedge
/// of it slides ([`local_shear`]), all of it at its bank's density and over, and in a straight line between.
#[must_use]
pub fn footing_strength(
    kind: SoilKind,
    density: KilogramsPerCubicMeter,
    (cohesion, friction): (Pascals, Radians),
) -> (Pascals, Radians) {
    let soil = kind.params();
    let t = part(density.value(), soil.loose_density.value(), soil.bank_density.value());
    let (c, phi) = local_shear(cohesion, friction);
    let to = |from: f64, to: f64| from + (to - from) * t;
    let tan = to(libm::tan(phi.value()), libm::tan(friction.value()));
    (Pascals::new(to(c.value(), cohesion.value())), Radians::new(libm::atan(tan)))
}

/// How far `at` is from `from` to `to`, 0 to 1; nothing where they are not in that order.
fn part(at: f64, from: f64, to: f64) -> f64 {
    if to > from { ((at - from) / (to - from)).clamp(0.0, 1.0) } else { 0.0 }
}
