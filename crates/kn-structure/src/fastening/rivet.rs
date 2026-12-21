//! A solid or blind rivet (`damage-wear-structure.md` §4.3; MMPDS's joint allowables, EN 1999-1-1 §8.5): it gives in
//! shear across its shank, `n_s τ_u π d² / 4` over its `n_s` shear planes, or by tearing the thinnest sheet it bears
//! on, `d t F_bru`, whichever is less. The strengths are the rivet's and the sheet's own (a rivet alloy's `τ_u`, the
//! sheet's bearing ultimate at its edge distance), so a part's data carries them.

use kn_units::{Meters, Newtons, Pascals};

/// A rivet and the thinnest sheet it holds.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rivet {
    /// The shank's diameter `d`.
    pub diameter: Meters,
    /// Its shear planes: 1 joining two sheets, 2 joining three.
    pub planes: u32,
    /// The rivet's shear ultimate `τ_u`.
    pub shear_ultimate: Pascals,
    /// The thinnest sheet's thickness `t`.
    pub sheet: Meters,
    /// That sheet's bearing ultimate `F_bru` at the rivet's edge distance.
    pub bearing_ultimate: Pascals,
}

impl Rivet {
    /// The shear that cuts the shank.
    #[must_use]
    pub fn shear_off(&self) -> Newtons {
        let d = self.diameter.value();
        Newtons::new(f64::from(self.planes) * self.shear_ultimate.value() * core::f64::consts::PI * d * d / 4.0)
    }

    /// The force that tears the sheet at the rivet.
    #[must_use]
    pub fn bearing(&self) -> Newtons {
        Newtons::new(self.diameter.value() * self.sheet.value() * self.bearing_ultimate.value())
    }

    /// The force across the joint that breaks it: the lesser of the two.
    #[must_use]
    pub fn breaking_force(&self) -> Newtons {
        Newtons::new(self.shear_off().value().min(self.bearing().value()))
    }
}
