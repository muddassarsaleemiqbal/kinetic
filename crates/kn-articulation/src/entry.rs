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
    /// A loop joint's accumulated row impulses (3 linear, then up to 3 angular, those its dry friction's where the joint
    /// turns), kept across substeps.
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
    /// The impulses its stops (lower, upper) held through the current substep's free motion (`kn-constraint`,
    /// `held.rs`): their rows start from these.
    #[serde(default)]
    pub held: [f64; 2],
    /// How a loop joint with dry friction stood turned at the substep's start, its child's frame in its parent's
    /// (`kn-constraint`, `turning.rs`).
    #[serde(default)]
    pub turned: kn_math::DQuat,
    /// The share of a loop joint's held force let go of through the current substep's free motion (`kn-constraint`,
    /// `held/cut.rs`).
    #[serde(default)]
    pub let_go: f64,
    /// Whether its dry friction slipped over the last substep, by degree of freedom (`kn-constraint`, `rows.rs`,
    /// `Kind::Bounded`).
    #[serde(default)]
    pub slid: [bool; 3],
    /// A generalized drive force on the joint (a motor's torque), held until changed.
    pub drive: f64,
    /// The drive's fall per unit of joint rate (N·m·s/rad or N·s/m), solved implicitly.
    pub drive_damping: f64,
}

/// A ratio coupling between joints, rigid, or compliant ([`Compliant`]).
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct CouplingEntry {
    /// (joint index, coefficient) terms: `Σ cₖ qₖ` is held at its value when the coupling was made. A compliant
    /// coupling's joints, each with a coefficient of 1 (its rows' own coefficients are in [`Compliant::rows`]).
    pub terms: Vec<(usize, f64)>,
    /// The value `Σ cₖ qₖ` is held at.
    pub rest: f64,
    /// Its accumulated impulse, kept across substeps.
    pub lambda: f64,
    /// The share of `lambda` that the next free motion does not hold, as an external row's ([`crate::ExternalEntry`]).
    #[serde(default)]
    pub let_go: f64,
    /// Its generalized force over the last step.
    pub load: f64,
    /// A compliant coupling's rows, set each step; `None` for a rigid one.
    pub compliant: Option<Box<Compliant>>,
}

impl core::fmt::Debug for CouplingEntry {
    // A rigid coupling's record reads as it did before compliant couplings, so a world's state written for its hash
    // (`kn-physics`, `World::write_state`) is unchanged where it has none.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut d = f.debug_struct("CouplingEntry");
        d.field("terms", &self.terms).field("rest", &self.rest).field("lambda", &self.lambda).field("load", &self.load);
        if self.let_go != 0.0 {
            d.field("let_go", &self.let_go);
        }
        if let Some(c) = &self.compliant {
            d.field("compliant", c);
        }
        d.finish()
    }
}

/// A compliant coupling's rows (`docs/decisions.md`, §133): each row `t` a velocity constraint on its joints,
/// `Σ J_tk q̇_k − b_t + Σ_s Γ_ts λ_s = 0`, solved in the substep's joint blocks with the coupling's whole compliance
/// `Γ = Y / h` (`h` the substep): an implicit damper of matrix `Jᵀ Y⁻¹ J` about the target rates. A network's ports
/// coupled through its nodes take it (`kn-couple`): each row a node, `J` the oil (or charge) the ports move there per
/// unit of their joints' rates, `Y⁻¹` the network's impedance between the nodes, and `λ / h` the change in the nodes'
/// pressures over the substep.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Compliant {
    /// Each row's terms: (place in the coupling's terms, coefficient), at most three a row.
    pub rows: Vec<Vec<(usize, f64)>>,
    /// The rows' admittance `Y`, rows by rows, row-major: symmetric and positive definite.
    pub admittance: Vec<f64>,
    /// Each row's target rate `b_t`.
    pub targets: Vec<f64>,
    /// Each row's impulse over the last substep.
    pub lambda: Vec<f64>,
}

/// Each driven joint's drive and its damping, by (tree, link).
#[must_use]
pub fn drives<'j>(joints: impl IntoIterator<Item = &'j JointEntry>) -> BTreeMap<(usize, usize), (f64, f64)> {
    joints
        .into_iter()
        .filter_map(|j| match j.place {
            JointPlace::Tree { tree, link } if j.drive != 0.0 || j.drive_damping != 0.0 => {
                Some(((tree, link), (j.drive, j.drive_damping)))
            }
            _ => None,
        })
        .collect()
}
