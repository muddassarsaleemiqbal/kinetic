//! The general solver's acceptance of a part's present potentials: what its Newton iteration tests before it stops
//! (`Component::iterate`), every node's balance within tolerance and the step from here within the potentials', made
//! once at the present potentials without moving them. A gate uses it on another path's answer (the radial path's,
//! `radial.rs`): an answer the general solver accepts is one it could itself have stopped at.

use super::{Around, Component};
use crate::Scalar;
use kn_sparse::Lu;

impl<S: Scalar> Component<S> {
    /// Whether the general solver's stopping tests pass at the present potentials; nothing the next solve or the
    /// commit reads is changed.
    pub(crate) fn accepts(&mut self, around: Around<'_, S>) -> bool {
        let (kept, here, residual) = (self.linear_kept, self.residual_here, self.residual);
        self.linear_kept = false;
        let mut lu = core::mem::replace(&mut self.lu, Lu::symbolic(0, &[]));
        let mut step = core::mem::take(&mut self.work.step);
        let r = self.stamp(&mut lu, around, false, &mut step);
        let accepted = lu.factor().is_ok() && {
            lu.solve(&mut step);
            r <= 1.0
                && step
                    .iter()
                    .zip(self.x.iter().skip(1))
                    .zip(self.domains.iter().skip(1))
                    .all(|((&s, &x), d)| s.magnitude() <= d.potential_tolerance() + 1e-9 * (x + s).magnitude())
        };
        self.work.step = step;
        self.lu = lu;
        (self.linear_kept, self.residual_here, self.residual) = (kept, here, residual);
        accepted
    }
}
