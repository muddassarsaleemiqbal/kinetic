//! The free motion's drift in the rows of trees that hold forces.
//!
//! A tree that holds forces (`held.rs`) is integrated to the free motion's end, and its rows are built and solved
//! there: its velocities are the free motion's end velocities, and read through the substep start's lever arms they
//! were not the links' velocities. On a whipping chain the rows drove the wrong velocities to zero, its positions
//! were then projected through the start's response, which no longer converged, and a 60-link chain sliding off a
//! bar blew up (`kn-physics` test `a_chain_sliding_off_a_bar_keeps_its_energy`).
//!
//! The positions then move on from the free motion's end by `h Δv` (`Tree::integrate_positions`), so such a row's
//! position after the substep is its position when built plus `h J (v − v_free)`. Its `c` is given `−h J v_free`,
//! so that `c + h J v` is where the positions will be, as for every other row. A lone body on such a row is moved
//! by the packed solver from the substep's start by `h v` plus its free motion's drift (`BodyMass::drift`), which is
//! added the same way.

use kn_body::Sv;

use crate::Scene;
use crate::lone::STILL;
use crate::rows::{Row, Side};
use crate::view::View;

impl Scene<'_> {
    /// Adds the drift to the position of each row touching a tree that holds forces.
    pub(crate) fn add_drift(&self, rows: &mut [Row]) {
        let h = self.substep();
        for row in rows {
            if crate::rows::row_trees(row).into_iter().flatten().any(|t| self.holds(t)) {
                row.c += self.row_drift(row, h);
            }
        }
    }

    /// How much farther the row's sides move over the substep than `h J v` reads, beyond their positions when built.
    fn row_drift(&self, row: &Row, h: f64) -> f64 {
        row.sides
            .iter()
            .map(|s| match *s {
                Side::Body { tree, link, j, .. } if self.holds(tree) => {
                    self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| -h * l.v.dot(j))
                }
                Side::Body { tree, j, .. } => self
                    .lone
                    .index
                    .get(tree)
                    .copied()
                    .filter(|&i| i != STILL)
                    .and_then(|i| self.lone.body_drift(i, h))
                    .map_or(0.0, |(dx, dth)| Sv::new(dth, dx).dot(j)),
                Side::Dof { tree, link, j } if self.holds(tree) => {
                    self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| -h * l.qd.dot(j))
                }
                Side::Dof { .. } | Side::Still => 0.0,
            })
            .sum()
    }
}
