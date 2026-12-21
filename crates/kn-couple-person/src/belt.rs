//! The seat belt on a seated occupant (`person-motion-interaction.md` §3.1, steps 4 and 6; UN ECE R16; PER-06 (b)).
//!
//! A seated person is one rigid body with the occupant's mass (§3.1, step 6: the reduced seated body), resting on the
//! seat and backrest by contact. Buckled, the belt is two one-sided webbing rows from the occupant to the cab's
//! anchors, a lap belt across the pelvis and a diagonal across the torso, each along the cab's forward axis: they pull
//! the occupant back, never push, with the webbing's stretch (about 10 % of its length at the load limiter's force,
//! the middle of §3.1's 8–12 %) and no more than the load limiter's force (4 kN, the middle of §3.1's 2–6 kN).
//! Locked: the retractor's lock above 0.45 g is taken as locked from the buckle on.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_units::{Meters, Newtons};

use crate::rig::SpawnError;

/// The load limiter's force, each webbing: the middle of §3.1's 2–6 kN.
pub const LIMITER: Newtons = Newtons::new(4_000.0);
/// The webbing's stretch at the limiter's force, of its length: the middle of §3.1's 8–12 %.
pub const STRETCH: f64 = 0.10;
/// The webbing's free length from anchor to occupant, each (estimate, `docs/decisions.md` §421).
pub const WEBBING: Meters = Meters::new(1.2);
/// The webbing's damping, N·s/m (estimate, §421).
const DAMPING: f64 = 1.0e3;

/// A buckled belt: the lap row and the diagonal's.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Belt {
    /// The lap belt's and the diagonal's rows.
    pub rows: [ExternalRowId; 2],
}

/// Buckles `occupant` into `cab`: webbing rows through the world points `lap` and `chest` on the occupant, pulling
/// it back along `forward` (the cab's forward axis, world) against the cab.
///
/// # Errors
///
/// A body the world does not have.
pub fn buckle(
    world: &mut World,
    occupant: BodyId,
    cab: BodyId,
    (lap, chest): (DVec3, DVec3),
    forward: DVec3,
) -> Result<Belt, SpawnError> {
    let forward = forward.normalize_or(DVec3::X);
    let stiffness = LIMITER.value() / (STRETCH * WEBBING.value());
    let mut rows = Vec::with_capacity(2);
    for at in [lap, chest] {
        let sides = [
            RowSide::Body { body: occupant, force: forward, point: at, moment: DVec3::ZERO },
            RowSide::Body { body: cab, force: -forward, point: at, moment: DVec3::ZERO },
        ];
        // Pulling back only: the force within [−limiter, 0] along the forward axis.
        let kind =
            ExternalKind::Compliant { stiffness, damping: DAMPING, position: 0.0, least: -LIMITER.value(), most: 0.0 };
        rows.push(world.add_external_row(&sides, kind).map_err(|_| SpawnError::Joint)?);
    }
    let rows: [ExternalRowId; 2] = rows.try_into().map_err(|_| SpawnError::Joint)?;
    Ok(Belt { rows })
}

impl Belt {
    /// The webbing's forces, lap then diagonal, N (negative pulling back).
    #[must_use]
    pub fn forces(&self, world: &World) -> [f64; 2] {
        self.rows.map(|r| world.external_row_force(r).unwrap_or(0.0))
    }
}
