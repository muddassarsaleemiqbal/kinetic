//! One island's passes of a substep, and all of them at once where nothing outside the general solver waits on them.
//!
//! Each pass over the islands is handed to the thread pool and waited for, which takes some 80 µs here, and there are a dozen a
//! substep; and each goes through every island's rows and trees again, a hundred people's nine megabytes, which no core's own
//! memory holds. So where the packed solver holds no body the two share ([`crate::Scene::passes_at_once`]), an island takes all its
//! passes in one go: its rows and its links are near at hand from the first to the last, and the threads meet once (decisions
//! §1374). The passes are the same, in the same order, and no island reads another's, so the results are too.

use kn_articulation::Smooth;
use kn_math::DVec3;

use super::Part;
use crate::block::Block;
use crate::closed::{acted_on, free_and_unpushed};
use crate::external::{measured_external, moved_external};
use crate::keep::{Kept, kept_of};
use crate::lone::Hand;
use crate::rows::Row;
use crate::solve::first_contact;
use crate::springs::Sprung;
use crate::substep::settle_momenta;

/// What an island's passes leave: what the world keeps of its rows, and how many of its trees were stopped.
#[derive(Debug, Default)]
pub(crate) struct Left {
    pub(crate) kept: Kept,
    pub(crate) faults: u64,
}

impl Part<'_> {
    /// The rows' masses and the joint rows' blocks.
    pub(crate) fn prepare(&mut self, rows: &mut [Row], blocks: &mut Vec<Block>) {
        for row in rows.iter_mut() {
            self.prepare_row(row);
        }
        // The joint rows' blocks are formed every substep. They were once kept through a step's substeps
        // while the same joint rows stood, the impulses applied through the trees' true responses; but a
        // block aged by a substep's motion is wrong by that motion times its impulses, and near a dependent
        // set of rows (four taut slings) it carried a 576 kg block's slings off at 30 rad/s within two
        // substeps (`kn-physics` test `a_slung_load_holds_at_the_set_substeps`).
        let count = first_contact(rows);
        self.note_others(rows.get(..count).unwrap_or(&[]));
        *blocks = self.joint_blocks(rows, count);
    }

    /// The projection of the positions.
    pub(crate) fn project(&mut self, rows: &mut [Row], blocks: &[Block], h: f64) {
        // A rope reads where the loop joints' projection moved its ends (`ropes.rs`, `Part::rope_moves`), not
        // where the contacts' projection did: that projection corrects a few micrometres of overlap a
        // substep, which a heavily damped rope's damper read as a rate of stretch and answered with up to five
        // times its load (#104).
        let ends = self.rope_ends(rows);
        let places = self.external_places(rows);
        let met = self.met_stops(rows, h);
        if met.is_empty() {
            self.project_blocks(rows, blocks, h);
        } else {
            let all: Vec<Block> = blocks.iter().cloned().chain(met).collect();
            self.project_blocks(rows, &all, h);
        }
        self.rope_moves(rows, &ends);
        self.external_moves(rows, &places, h);
        self.project_contacts(rows, h);
    }

    /// Every pass of a substep `h` from its rows on, under gravity `g`, the step's `last` or not; `joined` are the trees that a joint
    /// or a coupling with something else holds ([`crate::Scene::joined_outside`]), and `shared` the packed bodies of each part
    /// ([`crate::Scene::shared_by_part`]).
    pub(crate) fn passes(
        &mut self,
        (rows, blocks): (&mut Vec<Row>, &mut Vec<Block>),
        (joined, shared): (&[usize], &[Vec<usize>]),
        (g, h, last): (DVec3, f64, bool),
    ) -> Left {
        let shared = usize::try_from(self.trees.me).ok().and_then(|me| shared.get(me)).map_or(&[][..], Vec::as_slice);
        self.prepare(rows, blocks);
        self.hand(shared, Hand::Out);
        self.warm_start(rows);
        self.sweep(rows, blocks, true);
        let mut moved: Vec<Option<f64>> =
            rows.iter_mut().map(|row| moved_external(self, row, h).map(|(_, moved, _)| moved)).collect();
        self.move_springs(h);
        let (statics, general) = (self.statics, self.is_general);
        let steps = |i: usize, t: &kn_articulation::Tree| !t.asleep && general.get(i) == Some(&true);
        for (i, t) in self.trees.mine_mut() {
            if steps(i, t) {
                t.integrate_positions(statics, h);
            }
        }
        self.hand(shared, Hand::Placed);
        self.project(rows, blocks, h);
        for (row, moved) in rows.iter_mut().zip(&mut moved) {
            *moved = measured_external(self, row, (None, *moved), h).map_or(*moved, |(_, moved, _)| Some(moved));
        }
        self.measure_springs();
        self.hand(shared, Hand::Posed);
        self.sweep(rows, blocks, false);
        self.hand(shared, Hand::Back);
        let mut closed: Vec<usize> = Vec::new();
        for (i, t) in self.trees.mine_mut() {
            if steps(i, t) && free_and_unpushed(t) && !joined.contains(&i) {
                closed.push(i);
            }
        }
        let sprung: Vec<usize> = self.sprung.iter().map(Sprung::tree).collect();
        closed.retain(|t| !sprung.contains(t));
        let acted = acted_on(self, rows, |t| closed.contains(&t), closed.len());
        let mut faults = 0;
        for (i, t) in self.trees.mine_mut() {
            t.closed = closed.contains(&i) && !acted.contains(&i);
            if steps(i, t) {
                let smooth = if sprung.contains(&i) { Smooth::Held } else { Smooth::Free };
                faults += settle_momenta(t, statics, (g, h), smooth);
            }
        }
        if last {
            self.record_impulses(rows);
        }
        Left { kept: kept_of(self, (rows, &self.sprung), &moved, h), faults }
    }
}
