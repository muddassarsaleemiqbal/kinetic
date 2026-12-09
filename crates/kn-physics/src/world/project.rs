//! Position projection after a substep's positions are integrated.
//!
//! The free motion is integrated by Runge-Kutta, so a substep moves each joint by `h v` plus the free motion's
//! curvature (`½ h² a` and higher terms). Where a row is active (a resting contact, a limit that pushes, a gear
//! mesh), that curvature is the unconstrained one and carries the joint into the row: a box resting on the ground
//! sank, or hovered, by `½ g h²` each substep, and a stalled gear train read a speed while standing still. So each
//! active row's position is moved back to where its velocity puts it, `C₀ + h J v`, by the mass-weighted
//! displacement `M⁻¹ Jᵀ y` (the "post-stabilisation" of Cline & Pai, "Post-stabilization for rigid body
//! simulation with contact and constraints", ICRA 2003): exactly, block by block, for the joint rows; by a few
//! position-level Gauss-Seidel passes (Catto, "Box2D", non-linear Gauss-Seidel) for the contacts. A coupling is
//! projected to `C = 0` itself, so a gear's teeth never drift out of phase.

use super::block::{Block, REGULARISE, at, solve_dense};
use super::rows::{Kind, Owner, Row};
use super::{JointPlace, World};
use crate::articulation::JointPos;
use crate::joint::JointKind;

/// Position-level passes over the active contacts.
const CONTACT_PASSES: usize = 3;

impl World {
    /// A row's position now: a contact's separation, a limit's distance from its stop, a coupling's error.
    fn row_position(&self, row: &Row) -> Option<f64> {
        match (row.kind, row.owner) {
            (Kind::Normal { .. }, _) => Some(self.separation(&row.kind).0),
            (_, Owner::Coupling(ci)) => self.coupling_error(ci),
            (Kind::Limit, Owner::Limit { joint, upper }) => {
                let j = self.joints.get(joint)?;
                let JointPlace::Tree { tree, link } = j.place else { return None };
                let q = match self.trees.get(tree)?.links.get(link)?.q {
                    JointPos::Angle(a) | JointPos::Travel(a) => a,
                    _ => return None,
                };
                let [lo, hi] = match j.desc.kind {
                    JointKind::Hinge { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()])?,
                    JointKind::Slider { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()])?,
                    _ => return None,
                };
                Some(if upper { hi - q } else { q - lo })
            }
            _ => None,
        }
    }

    /// Where an active row's position should be: zero for a coupling, else where its velocity takes it.
    fn row_target(&self, row: &Row, h: f64) -> Option<f64> {
        match (row.kind, row.owner) {
            (_, Owner::Coupling(_)) => Some(0.0),
            (Kind::Normal { .. }, _) if row.lambda > 0.0 => Some(row.c + h * self.row_velocity(row)),
            // A hard stop also gives back any overlap.
            (Kind::Limit, _) if row.lambda > 0.0 => Some(kn_math::det::max(row.c + h * self.row_velocity(row), 0.0)),
            _ => None,
        }
    }

    /// Moves the bodies by the response to a position impulse `y` along a row.
    fn displace_row(&mut self, row: &Row, y: f64) {
        if row.fast[0].is_some() {
            for &(tree, response) in row.fast.iter().flatten() {
                if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.first_mut()) {
                    let d = response * y;
                    l.pose.position += d.lin;
                    l.pose.rotation = (kn_math::DQuat::from_scaled_axis(d.ang) * l.pose.rotation).normalize();
                }
            }
            return;
        }
        let statics = core::mem::take(&mut self.statics);
        for tree in Self::row_trees(row).into_iter().flatten() {
            let (sources, m) = Self::sources(&row.sides, tree, y);
            if let Some(t) = self.trees.get_mut(tree) {
                let d_root = t.propagate(sources.get(..m).unwrap_or(&[]));
                t.displace(&statics, d_root);
            }
        }
        self.statics = statics;
    }

    /// Projects every active row back to its target position (see the module documentation).
    pub(crate) fn project(&mut self, rows: &[Row], blocks: &[Block], h: f64) {
        for block in blocks {
            self.project_block(rows, block, h);
        }
        let first = super::solve::first_contact(rows);
        let targets: Vec<(usize, f64)> = rows
            .iter()
            .enumerate()
            .skip(first)
            .filter(|(_, r)| matches!(r.kind, Kind::Normal { .. }) && r.mass > 0.0)
            .filter_map(|(i, r)| self.row_target(r, h).map(|t| (i, t)))
            .collect();
        for _ in 0..CONTACT_PASSES {
            for &(i, target) in &targets {
                let Some(row) = rows.get(i).copied() else { continue };
                // Both ways: the row is pushing (λ > 0), so its velocity says where it is, and a body the free
                // motion's curvature left hovering above the ground is put back on it.
                let error = self.row_position(&row).unwrap_or(target) - target;
                if error != 0.0 {
                    self.displace_row(&row, -row.mass * error);
                }
            }
        }
    }

    /// Projects a block's active rows exactly: `A y = −(position − target)`.
    fn project_block(&mut self, rows: &[Row], block: &Block, h: f64) {
        let n = block.rows.len();
        let active: Vec<(usize, Row, f64)> = block
            .rows
            .iter()
            .enumerate()
            .filter_map(|(k, &ri)| {
                let row = rows.get(ri).copied()?;
                let target = self.row_target(&row, h)?;
                Some((k, row, target))
            })
            .collect();
        let f = active.len();
        if f == 0 {
            return;
        }
        let mut sub = vec![0.0; f * f];
        let mut y: Vec<f64> =
            active.iter().map(|(_, row, target)| target - self.row_position(row).unwrap_or(*target)).collect();
        for (r, &(i, ..)) in active.iter().enumerate() {
            for (c, &(k, ..)) in active.iter().enumerate() {
                let extra = if r == c { at(&block.a, n, i, i).abs() * REGULARISE } else { 0.0 };
                if let Some(slot) = sub.get_mut(r * f + c) {
                    *slot = at(&block.a, n, i, k) + extra;
                }
            }
        }
        if !solve_dense(&mut sub, &mut y, f) {
            return;
        }
        for ((_, row, _), &yk) in active.iter().zip(&y) {
            self.displace_row(row, yk);
        }
    }
}
