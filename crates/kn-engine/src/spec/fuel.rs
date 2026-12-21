//! The fuel's properties and how it ignites.
//!
//! - Diesel to EN 590: lower heating value 42.6 MJ/kg (`validation.md` MECH-05), stoichiometric air–fuel ratio 14.5
//!   (Heywood 2018, Table D.4, for a C₁₂H₂₃-like fuel: 14.5–14.6).
//! - Petrol: lower heating value 43.0 MJ/kg, stoichiometric 14.6 (Heywood 2018, Table D.4, gasoline 43–44 MJ/kg,
//!   14.6).

/// How the charge ignites.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Ignition {
    /// Spark ignition, premixed charge, with the fuel's research octane number.
    Spark {
        /// Research octane number.
        ron: f64,
    },
    /// Compression ignition, direct injection, with the fuel's cetane number.
    Compression {
        /// Cetane number.
        cetane: f64,
    },
}

/// A fuel.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fuel {
    /// Lower heating value, J/kg.
    pub lhv: f64,
    /// Stoichiometric air–fuel ratio by mass.
    pub stoich: f64,
    /// Ignition and its fuel quality.
    pub ignition: Ignition,
}

impl Fuel {
    /// Diesel to EN 590 with a cetane number of 51 (EN 590's minimum).
    #[must_use]
    pub const fn diesel() -> Self {
        Self { lhv: 42.6e6, stoich: 14.5, ignition: Ignition::Compression { cetane: 51.0 } }
    }

    /// Petrol of research octane `ron`.
    #[must_use]
    pub const fn petrol(ron: f64) -> Self {
        Self { lhv: 43.0e6, stoich: 14.6, ignition: Ignition::Spark { ron } }
    }

    /// True for compression ignition.
    #[must_use]
    pub const fn is_diesel(&self) -> bool {
        matches!(self.ignition, Ignition::Compression { .. })
    }
}
