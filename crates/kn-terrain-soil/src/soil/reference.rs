//! Published reference states: Wong's Table 2.3 rows (Wong, *Theory of Ground Vehicles*, 4th ed., Wiley, 2008),
//! as reproduced in NASA/TM-20250006958 (Schepelmann et al., 2025), Table 1, from Wong 2001, and checked against it
//! (`docs/research/verified-reference-data-A.md`, items 3 and 4). The validation tests use these rows exactly, and
//! the moisture states of clay and loam are anchored to them ([`crate::wetted`]).

use kn_units::{Pascals, Radians};

use crate::sinkage::Bekker;

/// One published terrain: its pressure–sinkage law and its Mohr–Coulomb strength.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reference {
    /// The terrain, as the table names it.
    pub name: &'static str,
    /// Its moisture content by weight, as the table gives it (empty where it gives none).
    pub moisture: &'static str,
    /// Its pressure–sinkage law.
    pub sinkage: Bekker,
    /// Its cohesion.
    pub cohesion: Pascals,
    /// Its angle of internal friction.
    pub friction: Radians,
}

/// Wong's Table 2.3 rows used here, in kN and degrees as published, held in SI.
pub const TABLE_2_3: [Reference; 10] = [
    Reference {
        name: "Dry sand",
        moisture: "0 %",
        sinkage: Bekker { n: 1.1, k_c: 0.99 * 1000.0, k_phi: 1528.43 * 1000.0 },
        cohesion: Pascals::new(1.04 * 1000.0),
        friction: Radians::new(28.0 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Sandy loam",
        moisture: "15 %",
        sinkage: Bekker { n: 0.7, k_c: 5.27 * 1000.0, k_phi: 1515.04 * 1000.0 },
        cohesion: Pascals::new(1.72 * 1000.0),
        friction: Radians::new(29.0 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Sandy loam",
        moisture: "22 %",
        sinkage: Bekker { n: 0.2, k_c: 2.56 * 1000.0, k_phi: 43.12 * 1000.0 },
        cohesion: Pascals::new(1.38 * 1000.0),
        friction: Radians::new(38.0 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Clayey soil",
        moisture: "38 %",
        sinkage: Bekker { n: 0.5, k_c: 13.19 * 1000.0, k_phi: 692.15 * 1000.0 },
        cohesion: Pascals::new(4.14 * 1000.0),
        friction: Radians::new(13.0 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Heavy clay",
        moisture: "25 %",
        sinkage: Bekker { n: 0.13, k_c: 12.7 * 1000.0, k_phi: 1555.95 * 1000.0 },
        cohesion: Pascals::new(69.95 * 1000.0),
        friction: Radians::new(34.0 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Heavy clay",
        moisture: "40 %",
        sinkage: Bekker { n: 0.11, k_c: 1.84 * 1000.0, k_phi: 103.27 * 1000.0 },
        cohesion: Pascals::new(20.69 * 1000.0),
        friction: Radians::new(6.0 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Lean clay",
        moisture: "22 %",
        sinkage: Bekker { n: 0.2, k_c: 16.43 * 1000.0, k_phi: 1724.69 * 1000.0 },
        cohesion: Pascals::new(68.95 * 1000.0),
        friction: Radians::new(20.0 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "LETE sand",
        moisture: "",
        sinkage: Bekker { n: 0.79, k_c: 102.0 * 1000.0, k_phi: 5301.0 * 1000.0 },
        cohesion: Pascals::new(1.3 * 1000.0),
        friction: Radians::new(31.1 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Snow (U.S.)",
        moisture: "",
        sinkage: Bekker { n: 1.6, k_c: 4.37 * 1000.0, k_phi: 196.72 * 1000.0 },
        cohesion: Pascals::new(1.03 * 1000.0),
        friction: Radians::new(19.7 * (core::f64::consts::PI / 180.0)),
    },
    Reference {
        name: "Snow (Sweden)",
        moisture: "",
        sinkage: Bekker { n: 1.44, k_c: 10.55 * 1000.0, k_phi: 66.08 * 1000.0 },
        cohesion: Pascals::new(6.0 * 1000.0),
        friction: Radians::new(20.7 * (core::f64::consts::PI / 180.0)),
    },
];
