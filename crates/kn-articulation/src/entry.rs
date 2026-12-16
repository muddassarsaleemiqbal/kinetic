//! The joint and coupling records a world keeps: where each joint lives, what it carries and its kept impulses.
//! They are the solvers' working state, shared between the physics crates, in SI units as plain `f64` like the
//! rest of the solvers' internals; the world's public interface (`kn-physics`) gives them their units.

use std::collections::BTreeMap;

use kn_structure::{JointLoad, Stress};

use crate::JointDesc;

/// Where a joint lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum JointPlace {
    /// A tree joint: the joint of this link.
    Tree {
        /// The tree's index.
        tree: usize,
        /// The link (in that tree) whose joint to its parent it is.
        link: usize,
    },
    /// A weld inside a composite link (`composite.rs`): the link holds both its bodies as riders, and the weld adds
    /// nothing to the solve. Its load is read from the composite's motion.
    Welded {
        /// The tree's index.
        tree: usize,
        /// The composite link.
        link: usize,
    },
    /// A loop-closing joint solved as constraint rows.
    Loop,
    /// Broken: it joins nothing any more.
    Broken,
}

/// A joint.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct JointEntry {
    /// How it was described.
    pub desc: JointDesc,
    /// Its parent body's index.
    pub parent: usize,
    /// Its child body's index.
    pub child: usize,
    /// Where it lives.
    pub place: JointPlace,
    /// The load it carried over the last step.
    pub load: JointLoad,
    /// Its member's stresses over the last step, if it holds a member.
    pub stress: Option<Stress>,
    /// A loop joint's accumulated row impulses (3 linear, then up to 3 angular), kept across substeps.
    pub lambda: [f64; 6],
    /// The substep's length those impulses were gathered over, in seconds (0 before any).
    pub lambda_step: f64,
    /// The forces its held rows carried over the substep before the last (impulse over its substep): a loop joint's
    /// 3 linear forces, world, N; a tree joint's stops at 3 and 4. What a held force must have persisted through
    /// (`kn-constraint`, `held.rs`).
    pub before: [f64; 6],
    /// Whether its stops' kept impulses are held only as far as they persisted: they were kept in an island with a
    /// loop joint's rows, solved with them (`kn-constraint`, `held.rs`).
    pub persist: bool,
    /// A generalized drive force on the joint (a motor's torque), held until changed.
    pub drive: f64,
    /// The drive's fall per unit of joint rate (N·m·s/rad or N·s/m), solved implicitly.
    pub drive_damping: f64,
}

/// A ratio coupling between joints.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CouplingEntry {
    /// (joint index, coefficient) terms: `Σ cₖ qₖ` is held at its value when the coupling was made.
    pub terms: Vec<(usize, f64)>,
    /// The value `Σ cₖ qₖ` is held at.
    pub rest: f64,
    /// Its accumulated impulse, kept across substeps.
    pub lambda: f64,
    /// Its generalized force over the last step.
    pub load: f64,
}

/// Each driven joint's drive and its damping, by (tree, link).
#[must_use]
pub fn drives(joints: &[JointEntry]) -> BTreeMap<(usize, usize), (f64, f64)> {
    joints
        .iter()
        .filter_map(|j| match j.place {
            JointPlace::Tree { tree, link } if j.drive != 0.0 || j.drive_damping != 0.0 => {
                Some(((tree, link), (j.drive, j.drive_damping)))
            }
            _ => None,
        })
        .collect()
}
