//! What a far vehicle's own shape and hull say of it (`lod-systems.md` §2.2), swept from what was built.

use kn_math::DVec3;
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, SquareMeters};

use crate::{AeroPolar, Afloat, HullTable};

/// Its tables, where it has been swept for them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Built {
    /// Its shape's polar: read in place of its drag area.
    pub shape: Option<AeroPolar>,
    /// Its hull's hydrostatics, and its centre of mass over its keel.
    pub hull: Option<(HullTable, Meters)>,
}

impl Built {
    /// The air's drag against its way, N, going at `v` in a wind `[with, across]` of `density`: by its shape's polar, else by its drag `area` along the air that meets it.
    pub(crate) fn drag(&self, area: SquareMeters, v: f64, [with, across]: [f64; 2], density: f64) -> f64 {
        let air = DVec3::new(with - v, 0.0, across);
        match &self.shape {
            Some(shape) => -shape.loads(air, KilogramsPerCubicMeter::new(density)).0.x,
            None => -0.5 * density * area.value() * air.length() * air.x,
        }
    }

    /// How its hull floats in water of `density` with `mass` in all. `None` if it is under, or stands on its side: its transverse metacentre has come down to its centre of mass.
    pub(crate) fn afloat(&self, mass: Kilograms, density: KilogramsPerCubicMeter) -> Option<Afloat> {
        let (table, centre) = self.hull.as_ref()?;
        table.afloat(mass, density, *centre).filter(|a| a.gm.0.value() > 0.0)
    }

    /// Whether `mass` in all, more than it was built with, takes its hull down in water of `density`.
    pub(crate) fn founders(&self, mass: f64, density: f64) -> bool {
        let (mass, density) = (Kilograms::new(mass), KilogramsPerCubicMeter::new(density));
        self.hull.is_some() && self.afloat(mass, density).is_none()
    }
}

/// How much more resistance a hull of `built` kg has with `mass` kg in all at the same speed: the two thirds power of what it displaces, the Admiralty coefficient's (Rawson & Tupper, *Basic Ship
/// Theory*, 5th ed., 2001, ch. 11).
pub(crate) fn laden(mass: f64, built: Kilograms) -> f64 {
    libm::cbrt((mass / built.value()) * (mass / built.value()))
}
