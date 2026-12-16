//! The frame's elastic modes as more of the table's modes: each beam's load in each mode's shape, so a check adds
//! the structure's motion above its static response (`Response`, `damage-wear-structure.md` §7.2 (2)) as one more
//! coefficient a mode. A mode's member loads are the static response to its inertial load `ω² M φ` (balanced, the
//! shape being orthogonal to the rigid motions), so a break corrects its column as it does any load's.

use kn_math::DVec3;

use super::table::{Coefficients, Influence, unit_loads};
use crate::{Frame, JointLoad, Mode};

impl Influence {
    /// Adds a mode to the table for each of `modes`, after the turning rate's (and any added before): its coefficient
    /// is the mode's motion above its static response ([`crate::Response::excess`]). The modes' member loads are
    /// those of the intact frame, corrected for the breaks applied so far. `frame` is the table's.
    pub fn vibrate(&mut self, frame: &Frame, modes: &[Mode]) {
        if modes.is_empty() {
            return;
        }
        // Each mode's force under a unit of each port mode, so a case's modal forces follow from its coefficients.
        let units = unit_loads(frame, &self.ports, &self.common);
        let earlier = self.vibration;
        let mut forcing = Vec::with_capacity(units.len() * (earlier + modes.len()));
        for (j, loads) in units.iter().enumerate() {
            forcing.extend((0..earlier).map(|k| self.forcing.get(j * earlier + k).copied().unwrap_or(0.0)));
            forcing.extend(modes.iter().map(|m| m.force(loads, DVec3::ZERO)));
        }
        self.forcing = forcing;
        let old = self.modes.max(1);
        let columns: Vec<Vec<JointLoad>> = modes
            .iter()
            .map(|m| {
                let mut loads = m.members().to_vec();
                for c in &self.cuts {
                    c.correct(&mut loads);
                }
                loads
            })
            .collect();
        let mut rows = Vec::with_capacity(self.members.len() * (old + modes.len()));
        for (b, row) in self.rows.chunks_exact(old).enumerate() {
            rows.extend_from_slice(row);
            rows.extend(columns.iter().map(|c| c.get(b).copied().unwrap_or_default()));
        }
        self.rows = rows;
        self.modes = old + modes.len();
        self.vibration += modes.len();
        self.reference.0.resize(self.modes, 0.0);
        self.index();
    }

    /// The table's elastic modes, [`Influence::vibrate`]'s.
    #[must_use]
    pub fn vibrating(&self) -> usize {
        self.vibration
    }

    /// The modal force on each of `modes` (the table's elastic modes, in the order [`Influence::vibrate`] took them)
    /// of the case of coefficients `c` on the frame turning at `omega` (rad/s, frame axes): what
    /// [`Mode::force`] gives for the same loads spread at the ports, without spreading them.
    #[must_use]
    pub fn modal_forces(&self, c: &Coefficients, modes: &[Mode], omega: DVec3) -> Vec<f64> {
        let each = self.vibration.max(1);
        modes
            .iter()
            .enumerate()
            .map(|(k, m)| {
                let applied: f64 = self
                    .forcing
                    .chunks_exact(each)
                    .zip(&c.0)
                    .map(|(row, cj)| cj * row.get(k).copied().unwrap_or(0.0))
                    .sum();
                applied + m.turning(omega)
            })
            .collect()
    }

    /// Sets `c`'s coefficients on the table's elastic modes to `excess`, mode by mode (each mode's motion above its
    /// static response); the modes past `excess` take none.
    pub fn excite(&self, c: &mut Coefficients, excess: &[f64]) {
        c.0.resize(self.modes, 0.0);
        let start = self.modes.saturating_sub(self.vibration);
        for (k, slot) in c.0.iter_mut().skip(start).enumerate() {
            *slot = excess.get(k).copied().unwrap_or(0.0);
        }
    }
}
