//! Compliant couplings (`kn-articulation`, [`Compliant`]): rows on joints' rates with a dense compliance, set each
//! step, which the joint blocks solve implicitly in every substep (`docs/decisions.md`, §133). A network's ports that
//! push each other through its nodes (a pump and the cylinder it feeds) are coupled through one (`kn-couple`).

use kn_articulation::{Compliant, CouplingEntry, JointPlace, JointPos};

use super::{CouplingId, JointError, JointId, World};

/// The most joints a compliant row may act on: a row's sides (`kn-constraint`, `rows.rs`).
pub const MOST_ROW_JOINTS: usize = 3;

impl World {
    /// Adds a compliant coupling among `joints` (two or more, each an unbroken hinge or slider in a tree, none
    /// twice), with no rows until [`World::set_compliant_coupling`] gives it some. Its joints' trees are one island
    /// from now on, as a ratio coupling's are.
    ///
    /// A tree a loop joint closes on is not coupled (see [`World::closes_a_loop`]).
    ///
    /// # Errors
    ///
    /// Fewer than two joints, a joint named twice, one that is not an unbroken hinge or slider in a tree, or one on a
    /// tree a loop joint closes on ([`JointError::NotCouplable`]).
    pub fn add_compliant_coupling(&mut self, joints: &[JointId]) -> Result<CouplingId, JointError> {
        if joints.len() < 2 || joints.iter().enumerate().any(|(i, j)| joints.iter().skip(i + 1).any(|k| k == j)) {
            return Err(JointError::BadCouplingTerms);
        }
        for joint in joints {
            let j = self.joints.get(self.joint_at(*joint)).ok_or(JointError::NotCouplable)?;
            let JointPlace::Tree { tree, link } = j.place else { return Err(JointError::NotCouplable) };
            if !matches!(
                self.trees.get(tree).and_then(|t| t.links.get(link)).map(|l| l.q),
                Some(JointPos::Angle(_) | JointPos::Travel(_))
            ) {
                return Err(JointError::NotCouplable);
            }
        }
        if self.closes_a_loop(joints.iter().map(|j| self.joint_at(*j))) {
            return Err(JointError::NotCouplable);
        }
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.couplings.push(CouplingEntry {
            let_go: 0.0,
            terms: joints.iter().map(|j| (self.joint_at(*j), 1.0)).collect(),
            rest: 0.0,
            lambda: 0.0,
            load: 0.0,
            compliant: Some(Box::default()),
        });
        Ok(CouplingId(self.couplings.len() - 1))
    }

    /// Sets a compliant coupling's rows for the steps to come: each row's terms (a joint by its place in the
    /// coupling's joints, and its coefficient; at most [`MOST_ROW_JOINTS`] joints a row), the rows' admittance `Y`
    /// (rows by rows, row-major, symmetric positive definite) and each row's target rate. With no rows the coupling
    /// is slack. Anything not finite, a row on a joint it does not have or on too many, a matrix of the wrong size or
    /// not symmetric, or a diagonal that is not positive, leaves it slack and is counted ([`World::refused`]).
    /// Ignored for a coupling that is not compliant. Wakes its joints' trees while it has rows, as a drive does.
    pub fn set_compliant_coupling(
        &mut self,
        coupling: CouplingId,
        rows: &[Vec<(usize, f64)>],
        admittance: &[f64],
        targets: &[f64],
    ) {
        // A loop joint closed on its trees since it was added: slack, as it would not have been added.
        let looped = self
            .couplings
            .get(coupling.0)
            .is_some_and(|c| c.compliant.is_some() && self.closes_a_loop(c.terms.iter().map(|t| t.0)));
        let Some(c) = self.couplings.get_mut(coupling.0) else { return };
        let joints = c.terms.len();
        let Some(compliant) = c.compliant.as_deref_mut() else { return };
        let n = rows.len();
        let at = |r: usize, k: usize| admittance.get(r * n + k).copied().unwrap_or(f64::NAN);
        let sound = admittance.len() == n * n
            && targets.len() == n
            && targets.iter().chain(admittance).all(|x| x.is_finite())
            && rows.iter().all(|row| {
                row.len() <= MOST_ROW_JOINTS
                    && row.iter().all(|&(k, x)| k < joints && x.is_finite())
                    && row.iter().enumerate().all(|(i, a)| row.iter().skip(i + 1).all(|b| b.0 != a.0))
            })
            && (0..n).all(|r| at(r, r) > 0.0 && (0..r).all(|k| at(r, k) == at(k, r)));
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        if !sound {
            *compliant = Compliant::default();
            self.refused += 1;
            return;
        }
        if looped {
            *compliant = Compliant::default();
            return;
        }
        // Its rows' last impulses are kept while it has as many: held through the next free motion (`kn-constraint`,
        // `held.rs`), they carry its push on as a ratio coupling's do.
        if compliant.lambda.len() != n {
            compliant.lambda = vec![0.0; n];
        }
        compliant.rows = rows.to_vec();
        compliant.admittance = admittance.to_vec();
        compliant.targets = targets.to_vec();
        if n > 0 {
            let woken: Vec<usize> = c.terms.iter().map(|t| t.0).collect();
            for j in woken {
                self.wake_joint(j);
            }
        }
    }

    /// Whether a loop joint closes on a tree of any of `joints` (by index). Such a tree is left to its ports' lines:
    /// scene A's linkages, its pumps' and cylinders' ports coupled, opened a loop joint 5 to 29 mm within 4.6 s where
    /// a steering cylinder came to its stop, its stop and the loop joints of its linkage near dependent in the
    /// projection (`kn-constraint`, `project.rs`), and its displacements, ten times scene A's on its lines, carried the
    /// linkage off it (`docs/decisions.md`, §133).
    pub(crate) fn closes_a_loop(&self, joints: impl IntoIterator<Item = usize>) -> bool {
        let mut trees: Vec<usize> = joints
            .into_iter()
            .filter_map(|j| match self.joints.get(j).map(|j| j.place) {
                Some(JointPlace::Tree { tree, .. }) => Some(tree),
                _ => None,
            })
            .collect();
        trees.sort_unstable();
        trees.dedup();
        let on = |body: usize| self.tree_of(body).is_some_and(|t| trees.binary_search(&t).is_ok());
        self.joints.iter().filter(|j| j.place == JointPlace::Loop).any(|j| on(j.parent) || on(j.child))
    }

    /// A compliant coupling's rows as last set and their impulses over the last substep; `None` for a coupling that
    /// is not compliant.
    #[must_use]
    pub fn compliant_coupling(&self, coupling: CouplingId) -> Option<&Compliant> {
        self.couplings.get(coupling.0).and_then(|c| c.compliant.as_deref())
    }
}
