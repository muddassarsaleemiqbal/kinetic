//! Water in the topsoil: how fast it soaks in, what of it drains away and what the air can draw back out.
//!
//! The topsoil is one layer [`TOPSOIL`] deep, the part a wheel, a blade and the sun reach, holding water by its saturation. Its soils are read as the
//! texture classes nearest them: the design's sand as sand, its loam (Wong's sandy loam) as sandy loam, silt as silt loam and clay as clay.
//!
//! - Porosity, the wetting front's suction `ψ` and the conductivity `K` it soaks in at: W. J. Rawls, D. L. Brakensiek and N. Miller,
//!   "Green-Ampt infiltration parameters from soils data", *Journal of Hydraulic Engineering* 109(1), 1983, table 2.
//! - Water held against draining (at −33 kPa) and against roots (at −1,500 kPa): W. J. Rawls, D. L. Brakensiek and K. E. Saxton, "Estimation of
//!   soil water properties", *Transactions of the ASAE* 25(5), 1982.
//! - The exponent `b` of `K(S) = K S^(2b+3)`: R. B. Clapp and G. M. Hornberger, "Empirical equations for some soil hydraulic
//!   properties", *Water Resources Research* 14(4), 1978, table 2.
//! - Peat: the hemic peat of M. G. Letts and others, "Parametrization of peatland hydraulic properties for the Canadian Land
//!   Surface Scheme", *Atmosphere-Ocean* 38(1), 2000, its two held waters by its own `ψ = ψ_s S^(−b)`.
//!
//! Gravel and crushed rock have no class of their own and are read as sand, which lets water through slowest of the three.

use kn_units::{Meters, MetersPerSecond, Pascals};

use crate::SoilKind;

/// How deep the topsoil's one layer of water is.
pub const TOPSOIL: Meters = Meters::new(0.3);

/// A centimetre an hour in m/s.
const CM_HOUR: f64 = 0.01 / 3600.0;

/// The least water counted as soaked in, m: a dry soil's first wetting has not an endless pull.
const FIRST: f64 = 0.002;

/// What a soil does with water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoilWater {
    /// The share of it that is pores.
    pub porosity: f64,
    /// The water it holds against draining, by volume.
    pub field: f64,
    /// The water it holds against roots and the sun, by volume.
    pub wilting: f64,
    /// How fast it takes water in when wet through.
    pub conductivity: MetersPerSecond,
    /// The head its dry pores pull water in with.
    pub suction: Meters,
    /// Clapp and Hornberger's `b`.
    pub exponent: f64,
}

const SAND: SoilWater = SoilWater {
    porosity: 0.437,
    field: 0.091,
    wilting: 0.033,
    conductivity: MetersPerSecond::new(11.78 * CM_HOUR),
    suction: Meters::new(0.0495),
    exponent: 4.05,
};
const LOAM: SoilWater = SoilWater {
    porosity: 0.453,
    field: 0.207,
    wilting: 0.095,
    conductivity: MetersPerSecond::new(1.09 * CM_HOUR),
    suction: Meters::new(0.1101),
    exponent: 4.90,
};
const SILT: SoilWater = SoilWater {
    porosity: 0.501,
    field: 0.330,
    wilting: 0.133,
    conductivity: MetersPerSecond::new(0.65 * CM_HOUR),
    suction: Meters::new(0.1668),
    exponent: 5.30,
};
const CLAY: SoilWater = SoilWater {
    porosity: 0.475,
    field: 0.396,
    wilting: 0.272,
    conductivity: MetersPerSecond::new(0.03 * CM_HOUR),
    suction: Meters::new(0.3163),
    exponent: 11.4,
};
const PEAT: SoilWater = SoilWater {
    porosity: 0.88,
    field: 0.34,
    wilting: 0.18,
    conductivity: MetersPerSecond::new(2.0e-6),
    suction: Meters::new(0.0102),
    exponent: 6.1,
};

impl SoilWater {
    /// `kind`'s, none for snow, which melts instead.
    #[must_use]
    pub const fn of(kind: SoilKind) -> Option<&'static Self> {
        match kind {
            SoilKind::Sand | SoilKind::Gravel | SoilKind::CrushedRock => Some(&SAND),
            SoilKind::Loam => Some(&LOAM),
            SoilKind::Silt => Some(&SILT),
            SoilKind::Clay => Some(&CLAY),
            SoilKind::Peat => Some(&PEAT),
            SoilKind::Snow => None,
        }
    }

    /// The water a full topsoil holds, as a depth.
    #[must_use]
    pub fn full(&self) -> Meters {
        TOPSOIL * self.porosity
    }

    /// How fast ground at `saturation` can take water in: Green and Ampt's `K (1 + ψ (η − θ) / F)`, `F` the water its wetted soil already
    /// holds over what the sun cannot draw. Dry ground drinks, and ground wet through takes only what it passes on.
    #[must_use]
    pub fn intake(&self, saturation: f64) -> MetersPerSecond {
        let held = self.porosity * saturation.clamp(0.0, 1.0);
        let soaked = ((held - self.wilting) * TOPSOIL.value()).max(FIRST);
        self.conductivity * (1.0 + self.suction.value() * (self.porosity - held) / soaked)
    }

    /// How fast ground at `saturation` passes water down out of the topsoil: `K S^(2b+3)`, none once it holds only what it
    /// holds against its own weight.
    #[must_use]
    pub fn draining(&self, saturation: f64) -> MetersPerSecond {
        let s = saturation.clamp(0.0, 1.0);
        if s * self.porosity <= self.field {
            return MetersPerSecond::new(0.0);
        }
        self.conductivity * libm::pow(s, 2.0 * self.exponent + 3.0)
    }

    /// The share of what open water would lose to the air that ground at `saturation` does: all of it while it holds what it does not
    /// drain, less in a straight line as it dries, none once only roots' last water is left (R. G. Allen and others, *Crop
    /// Evapotranspiration*, FAO Irrigation and Drainage Paper 56, 1998, ch. 7, the falling rate of a drying soil).
    #[must_use]
    pub fn drying(&self, saturation: f64) -> f64 {
        ((saturation * self.porosity - self.wilting) / (self.field - self.wilting)).clamp(0.0, 1.0)
    }
}

/// The hold the water between its grains gives damp sand or gravel at `saturation`, as a cohesion: suction stress
/// `σ_s = S (S^(n/(1−n)) − 1)^(1/n) / α` of water, times `tan φ` (N. Lu, J. W. Godt and D. T. Wu, "A closed-form equation for effective
/// stress in unsaturated soil", *Water Resources Research* 46, 2010), with sand's `α` 14.5 /m, `n` 2.68 and residual water 0.045 of 0.43 (R. F. Carsel
/// and R. S. Parrish, "Developing joint probability distributions of soil water retention characteristics", *Water Resources Research*
/// 24(5), 1988). It is what a sand castle stands by: nothing dry, nothing drowned.
#[must_use]
pub fn damp_hold(saturation: f64, friction: kn_units::Radians) -> Pascals {
    const ALPHA: f64 = 14.5;
    const N: f64 = 2.68;
    const RESIDUAL: f64 = 0.045 / 0.43;
    const WATER: f64 = 9_806.65;
    let s = (saturation - RESIDUAL) / (1.0 - RESIDUAL);
    if s <= 0.0 || s >= 1.0 {
        return Pascals::new(0.0);
    }
    let pull = libm::pow((libm::pow(s, N / (1.0 - N)) - 1.0).max(0.0), 1.0 / N) / ALPHA;
    Pascals::new(WATER * s * pull * libm::tan(friction.value()))
}
