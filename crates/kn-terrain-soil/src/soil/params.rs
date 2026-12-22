//! Each soil kind's parameters at its reference state (`terrain.md` §3.5): Wong, *Theory of Ground Vehicles*, 4th
//! ed., Wiley, 2008, Table 2.3 and ch. 2; Bekker, *Introduction to Terrain-Vehicle Systems*, 1969; McKyes, *Soil
//! Cutting and Tillage*, 1985; Peurifoy, Schexnayder & Shapira, *Construction Planning, Equipment, and Methods*,
//! 2006; Das, *Principles of Foundation Engineering*, 2010. Where a source gives a range, the reference value is its
//! middle (the design's value in parentheses).

use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, PascalsPerMeter, Radians};

use crate::sinkage::{Bekker, Reload};

/// A soil's parameters at its reference moisture and compaction.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SoilParams {
    /// Its density in the bank, undisturbed.
    pub bank_density: KilogramsPerCubicMeter,
    /// Its density once dug and loose.
    pub loose_density: KilogramsPerCubicMeter,
    /// Its pressure–sinkage law (Bekker's `n`, `k_c`, `k_φ`).
    pub sinkage: Bekker,
    /// Its unloading and reloading stiffness, where a source gives it: Wong's repetitive loading, measured on LETE sand, two
    /// muskegs and two snows at Petawawa, as Wong, Jayakumar and Preston-Thomas print it ("Evaluation of the computer simulation
    /// model NTVPM for assessing military tracked vehicle cross-country mobility", DTIC AD1100668, appendix B, tables B.1, B.3
    /// and B.5). `None` for the rest, which it does not have.
    pub reload: Option<Reload>,
    /// Its cohesion `c`.
    pub cohesion: Pascals,
    /// Its angle of internal friction `φ`.
    pub friction: Radians,
    /// Its shear deformation modulus `K` (Janosi–Hanamoto), and for a brittle soil the displacement at its peak
    /// strength `K_w` (Wong–Preston-Thomas).
    pub shear_modulus: Meters,
    /// Its residual to peak strength ratio `K_r`: 1 for a ductile soil.
    pub residual_ratio: f64,
    /// Its soil–steel friction angle `δ`.
    pub steel_friction: Radians,
    /// Its soil–steel adhesion `c_a`.
    pub adhesion: Pascals,
    /// Its loose angle of repose.
    pub repose: Radians,
    /// Its grain or clod size.
    pub grain: Meters,
    /// Its elastic constants under a footing, where a source gives them for the kind: the middle of the ranges of Das,
    /// *Principles of Foundation Engineering*, 7th ed., 2010, the elastic parameters of soils. `None` until one is
    /// cited (silt, peat, snow and crushed rock are not in Das's table).
    #[serde(default)]
    pub elastic: Option<Elastic>,
}

/// A soil's elastic constants, as a footing on it sees them.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Elastic {
    /// Its Young's modulus `E_s`.
    pub young: Pascals,
    /// Its Poisson's ratio `ν_s`.
    pub poisson: f64,
}

/// Megapascals to pascals.
const MEGA: f64 = 1.0e6;

/// Degrees to radians, exact to the last bit of `π / 180`.
const fn deg(d: f64) -> Radians {
    Radians::new(d * (core::f64::consts::PI / 180.0))
}

/// kN/m^k to N/m^k.
const KILO: f64 = 1000.0;

/// Sand: dry or damp sand; sinkage and strength Wong's dry sand row (Wong 2008, Table 2.3), friction the middle of Das's 28–34°.
pub(crate) const SAND: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(1900.0),
    loose_density: KilogramsPerCubicMeter::new(1690.0),
    sinkage: Bekker { n: 1.1, k_c: 0.99 * KILO, k_phi: 1528.4 * KILO },
    // LETE sand (table B.1).
    reload: Some(Reload { k_0: PascalsPerMeter::new(0.0), a_u: 503.0 * MEGA }),
    cohesion: Pascals::new(1.04 * KILO),
    friction: deg(31.0),
    shear_modulus: Meters::new(0.02),
    residual_ratio: 1.0,
    steel_friction: deg(20.0),
    adhesion: Pascals::new(0.0 * KILO),
    repose: deg(33.0),
    grain: Meters::new(0.4e-3),
    // Das's medium dense sand, 17.25–27.60 MPa and 0.25–0.40: the middle of his three sands for a sand neither loose
    // nor dense.
    elastic: Some(Elastic { young: Pascals::new(22.425 * MEGA), poisson: 0.325 }),
};

/// Loam: sandy loam at 15 % moisture (Wong 2008, Table 2.3; cohesion McKyes 1985's 1.7–8 kPa, middle).
pub(crate) const LOAM: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(1750.0),
    loose_density: KilogramsPerCubicMeter::new(1400.0),
    sinkage: Bekker { n: 0.7, k_c: 5.27 * KILO, k_phi: 1515.0 * KILO },
    reload: None,
    cohesion: Pascals::new(5.0 * KILO),
    friction: deg(28.0),
    shear_modulus: Meters::new(0.025),
    residual_ratio: 0.85,
    steel_friction: deg(15.0),
    adhesion: Pascals::new(3.0 * KILO),
    repose: deg(35.0),
    grain: Meters::new(25.0e-3),
    // Das's silty sand, 10.35–17.25 MPa and 0.20–0.40.
    elastic: Some(Elastic { young: Pascals::new(13.8 * MEGA), poisson: 0.30 }),
};

/// Clay: firm clay; sinkage moduli Wong's heavy clay (WES) at 25 % moisture (Table 2.3), strength a softer firm clay inside the published 12–70 kPa (`terrain.md` §3.5, note on clay's default state).
pub(crate) const CLAY: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(2000.0),
    loose_density: KilogramsPerCubicMeter::new(1480.0),
    sinkage: Bekker { n: 0.13, k_c: 12.7 * KILO, k_phi: 1556.0 * KILO },
    reload: None,
    cohesion: Pascals::new(28.0 * KILO),
    friction: deg(24.0),
    shear_modulus: Meters::new(0.015),
    residual_ratio: 0.75,
    steel_friction: deg(12.0),
    adhesion: Pascals::new(6.0 * KILO),
    repose: deg(40.0),
    grain: Meters::new(60.0e-3),
    // Das's medium clay, 20.7–41.4 MPa, and his 0.20–0.50 for clay.
    elastic: Some(Elastic { young: Pascals::new(31.05 * MEGA), poisson: 0.35 }),
};

/// Gravel: dense sandy gravel (Das 2010; Peurifoy et al. 2006).
pub(crate) const GRAVEL: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(2150.0),
    loose_density: KilogramsPerCubicMeter::new(1920.0),
    sinkage: Bekker { n: 1.0, k_c: 0.5 * KILO, k_phi: 5500.0 * KILO },
    reload: None,
    cohesion: Pascals::new(0.0 * KILO),
    friction: deg(38.0),
    shear_modulus: Meters::new(0.015),
    residual_ratio: 0.95,
    steel_friction: deg(23.0),
    adhesion: Pascals::new(0.0 * KILO),
    repose: deg(37.0),
    grain: Meters::new(10.0e-3),
    // Das's sand and gravel, 69.0–172.5 MPa and 0.15–0.35.
    elastic: Some(Elastic { young: Pascals::new(120.75 * MEGA), poisson: 0.25 }),
};

/// Peat: muskeg, unfrozen (Wong 2008, Table 2.3, middle of its range).
pub(crate) const PEAT: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(1050.0),
    loose_density: KilogramsPerCubicMeter::new(820.0),
    sinkage: Bekker { n: 0.4, k_c: 8.0 * KILO, k_phi: 140.0 * KILO },
    // The mean of muskegs A and B (table B.3), their mat and peat together.
    reload: Some(Reload { k_0: PascalsPerMeter::new(0.135 * MEGA), a_u: 26.62 * MEGA }),
    cohesion: Pascals::new(4.5 * KILO),
    friction: deg(16.0),
    shear_modulus: Meters::new(0.1),
    residual_ratio: 0.6,
    steel_friction: deg(10.0),
    adhesion: Pascals::new(2.0 * KILO),
    repose: deg(28.0),
    grain: Meters::new(40.0e-3),
    elastic: None,
};

/// Silt: alluvial silt at 20 % moisture (Das 2010; Wong 2008).
pub(crate) const SILT: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(1800.0),
    loose_density: KilogramsPerCubicMeter::new(1450.0),
    sinkage: Bekker { n: 0.55, k_c: 10.5 * KILO, k_phi: 820.0 * KILO },
    reload: None,
    cohesion: Pascals::new(4.0 * KILO),
    friction: deg(22.0),
    shear_modulus: Meters::new(0.03),
    residual_ratio: 0.9,
    steel_friction: deg(12.0),
    adhesion: Pascals::new(2.0 * KILO),
    repose: deg(30.0),
    grain: Meters::new(15.0e-3),
    elastic: None,
};

/// Snow: U.S. and Harrison snow (Wong 2008, Table 2.3, middle of its range).
pub(crate) const SNOW: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(350.0),
    loose_density: KilogramsPerCubicMeter::new(220.0),
    sinkage: Bekker { n: 1.5, k_c: 6.5 * KILO, k_phi: 130.0 * KILO },
    // The mean of its two snows', 109.6 and 25.9 MN/m⁴ (table B.5): a crusted one and a softer.
    reload: Some(Reload { k_0: PascalsPerMeter::new(0.0), a_u: 67.8 * MEGA }),
    cohesion: Pascals::new(1.0 * KILO),
    friction: deg(21.0),
    shear_modulus: Meters::new(0.035),
    residual_ratio: 0.7,
    steel_friction: deg(8.0),
    adhesion: Pascals::new(0.3 * KILO),
    repose: deg(38.0),
    grain: Meters::new(5.0e-3),
    elastic: None,
};

/// Crushed rock: quarry or road aggregate (Das 2010; Peurifoy et al. 2006).
pub(crate) const CRUSHED_ROCK: SoilParams = SoilParams {
    bank_density: KilogramsPerCubicMeter::new(2300.0),
    loose_density: KilogramsPerCubicMeter::new(1700.0),
    sinkage: Bekker { n: 1.05, k_c: 0.0 * KILO, k_phi: 8500.0 * KILO },
    reload: None,
    cohesion: Pascals::new(0.0 * KILO),
    friction: deg(42.0),
    shear_modulus: Meters::new(0.012),
    residual_ratio: 0.95,
    steel_friction: deg(26.0),
    adhesion: Pascals::new(0.0 * KILO),
    repose: deg(39.0),
    grain: Meters::new(30.0e-3),
    elastic: None,
};
