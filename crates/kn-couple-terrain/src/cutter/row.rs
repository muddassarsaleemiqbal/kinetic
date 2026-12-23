//! A tool's lip in the ground: its cutting resistance as one resisting row, its vertical force tied to that row's.
//!
//! Reece's draft `H` is the soil's plastic failure load ahead of the lip (`kn_terrain_tool::cut`), the most the bank
//! resists the lip's advance with, never a force it pushes back with. It enters the solve as a one-sided capped row
//! (`ExternalKind::Resist`) through the lip along the way the lip moves, `0 ≤ λ ≤ h H`: while what drives the tool is
//! weaker than `H` the row holds the lip still against the bank, with no creep and no chatter, and once it is
//! stronger the row gives `H` and the lip cuts at the speed its drive allows (`terrain.md` §6.1, §6.2). A row in the
//! solve is what an explicit `H` cannot be: at 240 Hz an explicit 30 kN on a 500 kg bucket creeping at 0.02 m/s
//! reverses it by 0.25 m/s in one step.
//!
//! The cut's vertical force `V` goes with its draft: the soil's resultant on the tool face is one force, `P`, at the
//! soil–tool friction angle to the face's normal, so `V / H` is fixed by the face's rake and that friction
//! (`kn_terrain_tool`'s module, after McKyes, *Soil Cutting and Tillage*, 1985, ch. 4), whatever share of the failure
//! load the soil carries. So `V` is the row's own force times `V / H`, and a lip held still by a weak drive is pulled
//! down only by what the bank actually carries, never by the failure load's `V`. The design has it as a row dependent
//! on the cutting row inside the sweep, as friction depends on a contact's normal; the solver has no such row yet, so
//! here it is the last step's row force times the ratio of the cut that step held, applied for the coming step (`docs/decisions.md`
//! §134): one 240 Hz step behind, and bounded by what the row really carried.
//!
//! The cut's force for the coming step is found at the lip's point half a step ahead ([`Cutter::ahead`]): over a
//! step the bank's resistance changes as the lip moves through it, and the step's impulse `∫ H dt` is the midpoint
//! rule's `h H(x + v h / 2)`, second order, where the start of the step's `H` alone lets a lip that is hardening to
//! a stall overrun it by up to a whole step's travel.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain_tool::Cut;
use kn_units::Newtons;

/// A tool's lip and its cutting row.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cutter {
    body: BodyId,
    /// The lip's middle, in the body's frame.
    lip: DVec3,
    /// Where along it the bank holds it, in the body's frame.
    pull: DVec3,
    row: ExternalRowId,
    /// The vertical force per newton of draft of the cut last set: `V / H`, positive pulling the lip down.
    lift: f64,
}

impl Cutter {
    /// A lip at `lip` (the body's frame) on `body`, cutting nothing yet; its row is along `advance` (world), the way
    /// the lip will move.
    ///
    /// # Errors
    ///
    /// As [`World::add_external_row`]'s: a body not in this world or one that does not move, or an `advance` that is
    /// not finite.
    pub fn new(world: &mut World, body: BodyId, lip: DVec3, advance: DVec3) -> Result<Self, JointError> {
        let point = world.pose(body).ok_or(JointError::NoSuchBody)?.transform_point(lip);
        let side = RowSide::Body { body, force: -advance.normalize_or_zero(), point, moment: DVec3::ZERO };
        let row = world.add_external_row(&[side], ExternalKind::Resist { cap: 0.0, rate: 0.0 })?;
        Ok(Self { body, lip, pull: lip, row, lift: 0.0 })
    }

    /// The lip's point now, world.
    #[must_use]
    pub fn point(&self, world: &World) -> Option<DVec3> {
        world.pose(self.body).map(|p| p.transform_point(self.lip))
    }

    /// The lip's point half a step ahead at its velocity now: where the cut for the coming step is found (see the
    /// module).
    #[must_use]
    pub fn ahead(&self, world: &World) -> Option<DVec3> {
        let pose = world.pose(self.body)?;
        let (v, w) = world.velocity(self.body)?;
        let at = pose.transform_point(self.lip);
        Some(at + (v + w.cross(at - pose.position)) * (0.5 * world.settings().step.value()))
    }

    /// Has the bank hold it at `at` (the body's frame) from the next [`Self::prepare`] on.
    pub(crate) const fn hold_at(&mut self, at: DVec3) {
        self.pull = at;
    }

    /// Moves its lip to `lip` (the body's frame): worn back from where it was.
    pub(crate) const fn move_to(&mut self, lip: DVec3) {
        (self.lip, self.pull) = (lip, lip);
    }

    /// Sets the row for the coming step: along `advance` (world; the way the lip moves through the bank), capped at
    /// the cut's draft, or at nothing where `cut` is `None` (the lip out of the ground); and applies, for the coming
    /// step, the vertical force that goes with what the row carried over the last one (see the module). Returns
    /// `false` where the world refused the row (an `advance` or a cut that is not finite).
    pub fn prepare(&mut self, world: &mut World, advance: DVec3, cut: Option<&Cut>) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let at = pose.transform_point(self.pull);
        let carried = world.external_row_force(self.row).unwrap_or(0.0);
        let down = world.settings().gravity.normalize_or_zero();
        let vertical = self.lift * kn_math::det::max(carried, 0.0);
        if vertical != 0.0 && vertical.is_finite() {
            world.apply_force(self.body, down * vertical, at);
        }
        let (cap, lift) = match cut {
            Some(c) if c.draft.value() > 0.0 => (c.draft.value(), c.vertical.value() / c.draft.value()),
            _ => (0.0, 0.0),
        };
        self.lift = if lift.is_finite() { lift } else { 0.0 };
        let side =
            RowSide::Body { body: self.body, force: -advance.normalize_or_zero(), point: at, moment: DVec3::ZERO };
        world.set_external_row_sides(self.row, &[side])
            && world.set_external_row(self.row, ExternalKind::Resist { cap, rate: 0.0 })
    }

    /// The draft the bank carried over the last step: the row's force.
    #[must_use]
    pub fn draft(&self, world: &World) -> Newtons {
        Newtons::new(world.external_row_force(self.row).unwrap_or(0.0))
    }

    /// The vertical force per newton of draft the next step's vertical is found with: `V / H` of the cut last set,
    /// positive pulling the lip down.
    #[must_use]
    pub fn lift(&self) -> f64 {
        self.lift
    }

    /// The cutting row.
    #[must_use]
    pub fn row(&self) -> ExternalRowId {
        self.row
    }
}
