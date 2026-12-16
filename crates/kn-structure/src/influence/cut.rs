//! A break that leaves the frame in one piece, as a rank-six update of the table.
//!
//! Removing beam `d` is the intact frame with the load `d` carried applied back to its ends as a release: six
//! unit middle wrenches `eₖ`, each as equal and opposite end wrenches about the middle, solved on the frame's own
//! factors (and corrected for the earlier breaks), give every beam's response `H`. The release `q` that leaves `d`
//! carrying nothing solves `(I − H_d) q = L_d`, and every beam's load becomes `L + H q` (the
//! Sherman-Morrison-Woodbury identity, Golub & Van Loan, *Matrix Computations*, 4th ed., 2013, section 2.1.4).
//! `I − H_d` is singular exactly when `d` holds the frame together (removing it leaves a mechanism).

use kn_math::{DMat3, DQuat, DVec3};

use super::table::{Influence, PER_PORT};
use crate::{Frame, JointLoad, Load, Scratch};

/// Breaks a table keeps before it must be rebuilt: each holds every beam's six responses (0.74 MB on a 2,571-beam
/// chassis), and each update adds its rounding to the next.
pub const MAX_CUTS: usize = 8;

/// The largest growth an update may have, `‖(I − H_d)⁻¹‖ (1 + ‖H_d‖)`: the release solves `(I − H_d) q = L_d`, whose
/// entries carry rounding of about a double's epsilon times `1 + ‖H_d‖`, so its error is about this growth times the
/// epsilon, kept below the 5e-9 agreement the screen's [`super::GUARD`] allows for. (The condition number `‖A‖ ‖A⁻¹‖`
/// would not do: for a weld that holds the frame together `I − H_d` is rounding alone, small but no worse conditioned
/// than a sound one.)
const GROWTH: f64 = 5e-9 / f64::EPSILON;

/// Why a break was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CutError {
    /// No such beam, or it is broken already.
    Beam,
    /// The beam holds the frame together, or the update is too ill-conditioned to keep the table exact: rebuild
    /// the frame.
    Singular,
    /// [`MAX_CUTS`] breaks are applied already: rebuild the frame.
    Full,
    /// The frame given is not the one the table was built on (its [`Frame::fingerprint`] differs).
    Frame,
}

/// One applied break: its beam, `(I − H_d)⁻¹`, and every beam's response to its six releases.
#[derive(Clone, Debug)]
pub(super) struct Cut {
    pub(super) beam: usize,
    inverse: [[f64; 6]; 6],
    response: Vec<[JointLoad; 6]>,
}

/// A load's six components.
fn six(l: JointLoad) -> [f64; 6] {
    let [fx, fy, fz] = l.force.to_array();
    let [mx, my, mz] = l.moment.to_array();
    [fx, fy, fz, mx, my, mz]
}

/// `Σ qₖ rₖ`.
fn weigh(r: &[JointLoad; 6], q: &[f64; 6]) -> JointLoad {
    let mut out = JointLoad::default();
    for (l, &k) in r.iter().zip(q) {
        out.force += l.force * k;
        out.moment += l.moment * k;
    }
    out
}

/// `A x`.
fn apply(a: &[[f64; 6]; 6], x: &[f64; 6]) -> [f64; 6] {
    a.map(|row| row.iter().zip(x).map(|(p, q)| p * q).sum())
}

impl Cut {
    /// Corrects loads found on the intact frame (and the breaks before this one) for this break.
    pub(super) fn correct(&self, loads: &mut [JointLoad]) {
        let Some(&carried) = loads.get(self.beam) else { return };
        let q = apply(&self.inverse, &six(carried));
        for (l, r) in loads.iter_mut().zip(&self.response) {
            let d = weigh(r, &q);
            l.force += d.force;
            l.moment += d.moment;
        }
        if let Some(l) = loads.get_mut(self.beam) {
            *l = JointLoad::default();
        }
    }
}

impl Influence {
    /// Removes beam `beam` from the table, `frame` being the intact frame it was built on.
    ///
    /// # Errors
    ///
    /// See [`CutError`]; on an error the table is unchanged.
    pub fn cut(&mut self, frame: &Frame, beam: usize) -> Result<(), CutError> {
        // Its loads would be another frame's, silently (the round 18 review, nit 2).
        if frame.fingerprint() != self.frame {
            return Err(CutError::Frame);
        }
        if self.cuts.len() >= MAX_CUTS {
            return Err(CutError::Full);
        }
        let Some(b) = frame.beam(beam).filter(|_| !self.cuts.iter().any(|c| c.beam == beam)) else {
            return Err(CutError::Beam);
        };
        let span = frame.node_at(b.b) - frame.node_at(b.a);
        let length = span.length();
        if length <= 0.0 || !length.is_finite() {
            return Err(CutError::Beam);
        }
        // The beam's frame, as `Frame`'s elements take it, and each unit middle wrench as end wrenches about the middle.
        let turn = DMat3::from_quat(DQuat::from_rotation_arc(DVec3::X, span / length));
        let releases: Vec<[Load; 2]> = (0..PER_PORT)
            .map(|k| {
                let [x, y, z] = [k % 3 == 0, k % 3 == 1, k % 3 == 2].map(f64::from);
                let axis = turn * DVec3::new(x, y, z);
                let (f, m) = if k < 3 { (axis, DVec3::ZERO) } else { (DVec3::ZERO, axis) };
                let arm = span.cross(f) * 0.5;
                [Load { node: b.a, force: f, moment: m + arm }, Load { node: b.b, force: -f, moment: -m + arm }]
            })
            .collect();
        let cases: Vec<(&[Load], DVec3, DVec3)> =
            releases.iter().map(|r| (r.as_slice(), DVec3::ZERO, DVec3::ZERO)).collect();
        let mut columns = frame.member_loads_many(&cases, &mut Scratch::default());
        for (loads, _) in &mut columns {
            for c in &self.cuts {
                c.correct(loads);
            }
        }
        let response: Vec<[JointLoad; 6]> = (0..frame.beam_count())
            .map(|i| {
                let mut r = [JointLoad::default(); 6];
                for (slot, (loads, _)) in r.iter_mut().zip(&columns) {
                    *slot = loads.get(i).copied().unwrap_or_default();
                }
                r
            })
            .collect();
        let own = response.get(beam).copied().unwrap_or_default();
        // `I − H_d`: column k is the release k's effect on the beam's own six components.
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            for (k, slot) in row.iter_mut().enumerate() {
                let h = own.get(k).map_or(0.0, |l| six(*l).get(i).copied().unwrap_or(0.0));
                *slot = f64::from(u8::from(i == k)) - h;
            }
        }
        let inverse = invert(&m).ok_or(CutError::Singular)?;
        let h = norm(&own.map(six));
        if norm(&inverse) * (1.0 + h) > GROWTH {
            return Err(CutError::Singular);
        }
        let cut = Cut { beam, inverse, response };
        let modes = self.modes.max(1);
        let carried: Vec<[f64; 6]> =
            self.rows.get(beam * modes..(beam + 1) * modes).unwrap_or_default().iter().map(|l| six(*l)).collect();
        for (row, r) in self.rows.chunks_exact_mut(modes).zip(&cut.response) {
            for (l, d) in row.iter_mut().zip(&carried) {
                let delta = weigh(r, &apply(&cut.inverse, d));
                l.force += delta.force;
                l.moment += delta.moment;
            }
        }
        if let Some(row) = self.rows.get_mut(beam * modes..(beam + 1) * modes) {
            row.fill(JointLoad::default());
        }
        self.cuts.push(cut);
        self.index();
        Ok(())
    }

    /// Corrects loads found on the intact frame ([`Frame::member_loads`]) for the breaks applied so far, in order:
    /// the direct answer for the frame as it stands.
    pub fn release(&self, loads: &mut [JointLoad]) {
        for c in &self.cuts {
            c.correct(loads);
        }
    }

    /// The breaks applied so far.
    #[must_use]
    pub fn cuts(&self) -> usize {
        self.cuts.len()
    }
}

/// The infinity norm of a 6 × 6 matrix.
fn norm(a: &[[f64; 6]; 6]) -> f64 {
    a.iter().map(|row| row.iter().map(|v| v.abs()).sum::<f64>()).fold(0.0, kn_math::det::max)
}

/// The inverse of a 6 × 6 matrix by Gauss-Jordan elimination with partial pivoting (Golub & Van Loan, section 3.4),
/// or `None` if a pivot is zero or the result is not finite.
fn invert(a: &[[f64; 6]; 6]) -> Option<[[f64; 6]; 6]> {
    let mut a = *a;
    let mut b: [[f64; 6]; 6] = core::array::from_fn(|i| core::array::from_fn(|j| f64::from(u8::from(i == j))));
    for k in 0..6 {
        let p = (k..6)
            .max_by(|&i, &j| {
                let at = |r: usize| a.get(r).and_then(|row| row.get(k)).map_or(0.0, |v| v.abs());
                at(i).total_cmp(&at(j)).then(j.cmp(&i))
            })
            .unwrap_or(k);
        a.swap(k, p);
        b.swap(k, p);
        let (Some(&ak), Some(&bk)) = (a.get(k), b.get(k)) else { return None };
        let pivot = ak.get(k).copied().unwrap_or(0.0);
        if pivot == 0.0 {
            return None;
        }
        let (ak, bk) = (ak.map(|v| v / pivot), bk.map(|v| v / pivot));
        for (i, (ra, rb)) in a.iter_mut().zip(b.iter_mut()).enumerate() {
            if i == k {
                *ra = ak;
                *rb = bk;
                continue;
            }
            let t = ra.get(k).copied().unwrap_or(0.0);
            for (x, &y) in ra.iter_mut().zip(&ak) {
                *x -= t * y;
            }
            for (x, &y) in rb.iter_mut().zip(&bk) {
                *x -= t * y;
            }
        }
    }
    b.iter().flatten().all(|v| v.is_finite()).then_some(b)
}
