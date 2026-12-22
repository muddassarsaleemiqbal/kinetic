//! The car's engine and driveline in a save: read back over a driveline built the same way.

use kn_couple_lod::Running;
use kn_couple_machines::DrivelineLink;
use kn_lod_systems::Archetype;
use kn_physics::{BodyId, JointId};
use kn_units::Kelvin;

use super::{Change, Line, Power};
use crate::save::part;

/// What a save keeps of it: its driveline, what joins that to the world, its gear and driver, its engine and coolant.
type Kept = (Vec<u8>, DrivelineLink, (Vec<JointId>, Vec<BodyId>), (usize, Change), Running, f64, Kelvin, (f64, f64));

impl Power {
    /// It as bytes.
    pub(in crate::lod) fn save(&self) -> Result<Vec<u8>, String> {
        let line = self.line.parts.save().map_err(|e| format!("saving a driveline: {e}"))?;
        let bodies = (&self.joints, &self.bodies);
        let kept = (line, &self.link, bodies, (self.gear, self.change), &self.run, self.heard, self.coolant, self.fuel);
        part::write(&kept, "an engine")
    }

    /// The one [`Power::save`] wrote, of a car of `kind` read back too.
    pub(in crate::lod) fn read(kind: &Archetype, bytes: &[u8]) -> Result<Self, String> {
        let (saved, link, (joints, bodies), (gear, change), run, heard, coolant, fuel): Kept =
            part::read(bytes, "an engine")?;
        let mut line = Line::new(kind, gear);
        line.parts.load(&saved).map_err(|e| format!("reading a driveline: {e}"))?;
        Ok(Self { line, link, joints, bodies, gear, change, run, heard, coolant, fuel })
    }
}
