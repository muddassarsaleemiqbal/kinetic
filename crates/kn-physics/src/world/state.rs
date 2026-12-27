//! The world's state: its bodies, trees, joints, couplings and contacts, and the solvers' kept state.

use kn_articulation::{CouplingEntry, JointEntry, Tree};
use kn_body::{BodyEntry, Pose};
use kn_constraint::{Lone, Scene, Settings};
use kn_contact::{Broad, ContactSet, Now};
use kn_math::DVec3;

/// A body in a [`World`]: its index and its place's generation (`slots.rs`), so that the id of a body removed never
/// names the one made in its place.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct BodyId(pub(crate) usize, pub(crate) u32);

/// A joint in a [`World`], as a [`BodyId`] names a body.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct JointId(pub(crate) usize, pub(crate) u32);

/// Writes an id as its index, with its generation where its place was used before: `BodyId(3)`, `BodyId(3#1)`.
fn write_id(f: &mut core::fmt::Formatter<'_>, name: &str, index: usize, generation: u32) -> core::fmt::Result {
    match generation {
        0 => write!(f, "{name}({index})"),
        g => write!(f, "{name}({index}#{g})"),
    }
}

impl core::fmt::Debug for BodyId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write_id(f, "BodyId", self.0, self.1)
    }
}

impl core::fmt::Debug for JointId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write_id(f, "JointId", self.0, self.1)
    }
}

/// A rope in a [`World`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct RopeId(pub(crate) usize);

/// A ratio coupling (gears, belt, chain, rack, differential) in a [`World`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct CouplingId(pub(crate) usize);

/// Why a joint or coupling could not be made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointError {
    /// A body id that is not in this world, or was removed.
    NoSuchBody,
    /// Both bodies are static.
    BothStatic,
    /// A joint that closes a loop must be a ball, hinge or fixed joint.
    LoopKindUnsupported,
    /// A coupling term names a joint that is not a hinge or slider inside a tree, or is broken.
    NotCouplable,
    /// A coupling needs two or three terms, each with a finite ratio that is not zero.
    BadCouplingTerms,
    /// The two joint frames do not meet where the bodies stand now: the anchors are more than a millimetre
    /// apart, or the axes (all three, for a fixed joint or a slider) differ by more than a milliradian.
    FramesApart,
    /// The two moving bodies' masses differ by more than [`crate::limits::LARGEST_MASS_RATIO`] times.
    MassRatio,
    /// A rope or one of its rims has a size, stiffness, axis or tension that is not finite and positive.
    BadRope,
    /// An external row's sides or kind are not valid (`World::add_external_row`).
    BadExternalRow,
}

/// The world.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct World {
    pub(crate) settings: Settings,
    pub(crate) bodies: Vec<BodyEntry>,
    /// Static bodies' poses, by static index, and their body index.
    pub(crate) statics: Vec<Pose>,
    pub(crate) static_bodies: Vec<usize>,
    pub(crate) trees: Vec<Tree>,
    pub(crate) joints: Vec<JointEntry>,
    pub(crate) couplings: Vec<CouplingEntry>,
    /// The external rows (`world/external.rs`); a removed one has no sides.
    pub(crate) externals: Vec<kn_articulation::ExternalEntry>,
    /// The ropes, their bodies by index (`world/ropes.rs`).
    pub(crate) ropes: Vec<kn_rope::Rope<usize>>,
    /// The bodies made the ropes' mass nodes (`world/rope_nodes.rs`).
    pub(crate) rope_nodes: super::rope_nodes::RopeNodes,
    /// Contact points by body pair (lower index first), from the last step.
    pub(crate) contacts: ContactSet,
    /// The contact set being built, kept for its storage.
    pub(crate) spare_contacts: ContactSet,
    /// Each body at the step's start (`world/now.rs`).
    pub(crate) now: Vec<Now>,
    /// The awake trees' links at the last step's end, and how many trees there were then (`world/pool.rs`).
    pub(crate) awake_links: usize,
    pub(crate) trees_counted: usize,
    /// The broad phase's grid of still bodies, kept from step to step.
    pub(crate) broad: Broad,
    /// Bodies moved from outside (teleports), counted, so the still grid knows when to rebuild.
    pub(crate) moves: u64,
    /// The packed solver for lone bodies. A save leaves it out and a restored world starts it afresh, as a clone
    /// does (`Lone`'s `Clone`): it holds one step's working state, rebuilt at every step's start.
    #[serde(skip)]
    pub(crate) lone: Lone,
    /// Body pairs joined by a joint, which never collide (sorted).
    pub(crate) jointed: Vec<(usize, usize)>,
    /// Body pairs whose touching is modelled another way (a gear mesh's coupling), sorted.
    pub(crate) ignored: Vec<(usize, usize)>,
    /// Body pairs a member's break left inside each other, which do not collide until they come apart (`parting.rs`),
    /// sorted.
    pub(crate) parting: Vec<(usize, usize)>,
    /// Each body's collision group (0 for none): bodies in the same group never collide. Shorter than `bodies`
    /// when the last ones have none.
    pub(crate) groups: Vec<u32>,
    /// Each body's contact layers (`layers.rs`). Shorter than `bodies` when the last ones have the default.
    #[serde(default)]
    pub(crate) layers: Vec<super::ContactLayers>,
    /// Steps taken.
    pub(crate) steps: u64,
    /// Substeps in the current step: the settings' count, or more while something turns fast.
    pub(crate) substeps_now: usize,
    /// What the contacts' natural frequency is scaled by in the current substeps (`kn_constraint::Scene`'s
    /// `contact_scale`): 1, or the count a step is split by for a body pressed far above its weight (`loaded.rs`).
    pub(crate) contact_scale: f64,
    /// Each lone body's load as its contacts have held it, by body index (`loaded.rs`).
    pub(crate) pressed: Vec<super::loaded::Pressed>,
    /// Trees whose motion could not be integrated, counted (see [`World::faults`]).
    pub(crate) faults: u64,
    /// Contact constraints the packed solver left unsettled at their last sweep, since the world was made.
    pub(crate) unsettled: u64,
    /// The substep length the kept contact, limit and coupling impulses were solved at, 0 before the first (see
    /// [`World::rescale_impulses`]).
    pub(crate) impulse_step: f64,
    /// Inputs refused for not being finite: a drive or a force (see [`World::refused`]).
    pub(crate) refused: u64,
    /// Each tree's sleep at the last step's end (`world/step.rs`, `forget_walls`).
    pub(crate) slept: Vec<bool>,
    /// Whether welded links are merged into composite links (`world/composite.rs`).
    pub(crate) composites: bool,
    /// Trees to merge before the next step, sorted.
    pub(crate) unmerged: Vec<usize>,
    /// What each body carries, by body (`world/payload.rs`).
    pub(crate) payloads: std::collections::BTreeMap<usize, kn_articulation::Load>,
    /// Where a body's own mass is not centred on its origin or its axes are not principal, what it has beside the share
    /// kept there, by body (`world/reshape.rs`).
    pub(crate) shifted: std::collections::BTreeMap<usize, kn_articulation::Load>,
    /// Each body's added inertia, in its own axes about its centre of mass (`world/added.rs`).
    pub(crate) added: std::collections::BTreeMap<usize, kn_body::Si>,
    /// Each body's damping, in its own axes about its centre of mass (`world/damping.rs`).
    pub(crate) damping: std::collections::BTreeMap<usize, kn_body::Si>,
    /// What that is the sum of: its wings' and its hull's.
    #[serde(default)]
    pub(crate) damped: std::collections::BTreeMap<usize, [kn_body::Si; 2]>,
    /// What bodies carry for parts taken out of the world (`world/swap.rs`).
    #[serde(default)]
    pub(crate) stood: std::collections::BTreeMap<usize, kn_articulation::Load>,
    /// The locked joints (`world/lock.rs`).
    #[serde(default)]
    pub(crate) locks: super::lock::Locks,
    /// The joints holding tough members: how each is bent and whether it turns now (`world/yielding.rs`).
    #[serde(default)]
    pub(crate) yielding: std::collections::BTreeMap<usize, super::yielding::Yielding>,
    /// The joints whose friction follows their load (`world/bearing.rs`).
    #[serde(default)]
    pub(crate) bearings: std::collections::BTreeMap<usize, super::bearing::Rubbing>,
    /// The ball joints with limits, and the rows that hold them there (`world/swing.rs`).
    #[serde(default)]
    pub(crate) ball_stops: std::collections::BTreeMap<usize, super::swing::Stops>,
    /// The joints whose bodies touch each other past a radius of their anchor, and that radius, m (`world/folding.rs`).
    #[serde(default)]
    pub(crate) folding: std::collections::BTreeMap<usize, f64>,
    /// Whether any link may have riders (set when a composite is merged, never cleared): a world with none skips the
    /// composites' passes.
    pub(crate) has_riders: bool,
    /// Steps taken since contacts were last found (`world/step.rs`), and the time since the sleep update, s.
    pub(crate) since_detect: usize,
    /// Whether a packed body left the bounds its contacts were found for, as the last step wrote it back.
    pub(crate) escape_pending: bool,
    /// Whether bodies were put back where they were behind the contact search's back (`world/retake.rs`): the next looks at every body.
    #[serde(default)]
    pub(crate) contacts_unread: bool,
    /// Whether a tree fell asleep after the last contact search (`world/step.rs`): its pairs' normals are still
    /// those of the pose it was searched at, not the one it sleeps at, until a search finds them again.
    pub(crate) sleep_unsearched: bool,
    /// The forces applied for the coming step: each one's body, the world point it acts through, and the force
    /// (`World::apply_force`). What one can do to its tree's motion is found from the body's link as it is when read
    /// (`World::push_on`), so a mass or a merge changed after it was applied counts.
    pub(crate) pushes: Vec<(usize, DVec3, DVec3)>,
    /// What those forces and the drives do to every link of their trees over the coming step (`World::find_kicks`),
    /// found as the step begins and cleared with the forces.
    pub(crate) kicks: super::kicks::Kicks,
    /// Each joint's loop weight share (`World::loop_weight_shares`) and the edits count it was found at.
    pub(crate) loop_shares: Option<(u64, Vec<f64>)>,
    /// Whether none of its bodies may touch another ([`World::all_apart`]), and the structure's count it was found at.
    #[serde(skip)]
    pub(crate) apart: Option<(u64, bool)>,
    /// Members past ultimate that were free to break but over the step's cap, with their utilisation: they break
    /// in a later step (`breaks.rs`).
    pub(crate) deferred_breaks: Vec<(f64, usize)>,
    pub(crate) since_sleep: f64,
    /// Each tree's blocking state at the last sleep update (`sleep.rs`).
    pub(crate) blocking_last: Vec<bool>,
    /// Sleeping links whose mass changed quietly, and the step the first waiting for its check came (`reload.rs`).
    pub(crate) reloads: Vec<super::reload::Reload>,
    /// The contact search's schedule for the awake bodies (`active.rs`).
    pub(crate) active: super::active::Active,
    pub(crate) reload_due: Option<u64>,
    /// Steps since the sleep update.
    pub(crate) sleep_steps: usize,
    /// Each tree's sleep when the lone bodies' constraints were last packed, and the edits count then; `None` before
    /// the first packing.
    pub(crate) planned: Option<(Vec<bool>, u64, u64)>,
    /// Changes made to the world's structure through its interface (a body added, a joint made or broken, a teleport,
    /// a contact filter, a composite merged or split), counted: a packing made before one no longer holds.
    pub(crate) edits: u64,
    /// The places removed things left, and every place's generation (`slots.rs`).
    pub(crate) slots: super::slots::Slots,
    /// Cargo merging's state, while it is on (`cargo.rs`).
    pub(crate) cargo: Option<super::cargo::CargoState>,
    /// The solver a machine of many loops is stepped by whole, where the world was told to (`machine.rs`).
    pub(crate) machine: Option<Box<super::machine::Machine>>,
    /// The world as it stood before this step's solve, where a blow could break a member in it (`struck.rs`).
    #[serde(skip)]
    pub(crate) before: Option<Box<World>>,
    /// The trees that sit out the part of a step being made (`world/machine/parted.rs`); `None` between steps.
    #[serde(skip)]
    pub(crate) sitting: Option<Vec<bool>>,
    /// The machines stepped less often than their world (`world/paced.rs`).
    #[serde(default)]
    pub(crate) paced: super::paced::Paced,
    /// The trees whose joints the last step moved by the rates its substeps ended with ([`World::moved_by_ends`]), sorted.
    #[serde(default)]
    pub(crate) by_ends: Vec<usize>,
    /// What was found for those who asked since the last step (`asked.rs`): no part of the world's state.
    #[serde(skip)]
    pub(crate) asked: super::asked::Asked,
}

impl World {
    /// Writes everything the world carries from one step to the next, every number exactly (Rust's `Debug` prints a
    /// float as the shortest text that reads back to the same bits): every tree (poses, joint positions and rates,
    /// sleep flags, still times, the loop armature), joint and coupling (their kept impulses), rope, contact point
    /// (its kept impulses), and the step and substep counts. For checking that two runs agree bit for bit; two
    /// worlds that write the same go on the same.
    ///
    /// # Errors
    ///
    /// As `out`'s.
    pub fn write_state(&self, out: &mut impl core::fmt::Write) -> core::fmt::Result {
        write!(
            out,
            "{:?}{:?}{:?}{:?}{:?}{:?}{:?}",
            self.trees, self.joints, self.couplings, self.externals, self.ropes, self.contacts, self.statics
        )?;
        write!(
            out,
            "{} {} {} {:?} {} {} {:?} {} {:?} {}",
            self.steps,
            self.substeps_now,
            self.faults,
            self.impulse_step,
            self.awake_links,
            self.refused,
            self.slept,
            self.since_detect,
            self.since_sleep,
            self.escape_pending
        )?;
        write!(out, " {:?} {}", self.pushes, self.sleep_unsearched)?;
        write!(out, " {:?} {}", self.deferred_breaks, self.sleep_steps)?;
        if self.contacts_unread {
            write!(out, " unread")?;
        }
        if !(self.locks.is_empty() && self.stood.is_empty()) {
            write!(out, " {:?} {:?}", self.locks, self.stood)?;
        }
        if !self.shifted.is_empty() {
            write!(out, " {:?}", self.shifted)?;
        }
        if !self.yielding.is_empty() {
            write!(out, " {:?}", self.yielding)?;
        }
        if !self.folding.is_empty() {
            write!(out, " {:?}", self.folding)?;
        }
        if !self.bearings.is_empty() {
            write!(out, " {:?}", self.bearings)?;
        }
        self.paced.write(out)?;
        if self.ball_stops.is_empty() { Ok(()) } else { write!(out, " {:?}", self.ball_stops) }
    }

    /// The world as the constraint solvers see it, lent for one pass.
    pub(crate) fn scene(&mut self) -> Scene<'_> {
        Scene {
            settings: self.settings,
            substeps_now: self.substeps_now,
            contact_scale: self.contact_scale,
            bodies: &self.bodies,
            statics: &self.statics,
            trees: &mut self.trees,
            joints: &mut self.joints,
            couplings: &mut self.couplings,
            externals: &mut self.externals,
            contacts: &mut self.contacts,
            ropes: &mut self.ropes,
            lone: &mut self.lone,
            faults: &mut self.faults,
            unsettled: &mut self.unsettled,
        }
    }

    /// A body's current pose (static or link).
    pub(crate) fn pose_of(&self, body: usize) -> Pose {
        kn_constraint::pose_of(&self.bodies, &self.statics, &self.trees, body)
    }
}
