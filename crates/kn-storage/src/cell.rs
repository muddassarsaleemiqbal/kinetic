//! One electrochemical cell as a second-order Thevenin equivalent circuit (Plett, *Battery Management Systems*,
//! vol. 1, 2015, ch. 2): its open-circuit voltage from its charge and temperature, a series resistance `R_0`, two RC
//! pairs for the fast and slow polarisation, and a one-state hysteresis. Every chemistry in this crate is one of
//! these with its own parameters; lead-acid adds the two charge wells of `lead_acid`.

mod ocv;
mod spec;
pub(crate) mod state;
#[cfg(test)]
mod tests;

pub use ocv::{FITTED, Ocv, POINTS, T_REF, fitted};
pub use spec::{CellSpec, Impedance};
pub use state::{Cell, Step};

/// A cell's chemistry: what decides how it freezes, plates and runs away.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Chemistry {
    /// Lead-acid: flooded, EFB, AGM or VRLA.
    LeadAcid,
    /// Lithium nickel manganese cobalt oxide (or NCA) against graphite.
    Nmc,
    /// Lithium iron phosphate against graphite.
    Lfp,
    /// Lithium titanate against NMC or LMO.
    Lto,
}
