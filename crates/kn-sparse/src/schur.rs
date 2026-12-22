//! A Schur complement: a matrix's interior unknowns eliminated exactly, leaving the boundary's own system
//! (Kron 1939; Dörfler and Bullo, *Kron reduction of graphs*, IEEE Trans. Circuits Syst. I 60(1), 2013). For
//! `[Y_bb Y_bi; Y_ib Y_ii] [x_b; x_i] = [I_b; I_i]` it gives `Y_red = Y_bb − Y_bi Y_ii⁻¹ Y_ib` and keeps `Y_ii`'s
//! factorisation and the couplings, so the boundary's injection `I_red = I_b − Y_bi Y_ii⁻¹ I_i` and the interior's
//! values `x_i = Y_ii⁻¹ (I_i − Y_ib x_b)` follow exactly from any boundary solution.

use crate::{Lu, Scalar, SolveError};

/// A matrix's interior eliminated.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Schur<S: Scalar> {
    /// The interior's own matrix, factorised, in the interior's local order.
    lu_ii: Lu<S>,
    /// `Y_ib` by interior row: (boundary local column, value).
    y_ib: Vec<Vec<(usize, S)>>,
    /// `Y_bi` by boundary row: (interior local column, value).
    y_bi: Vec<Vec<(usize, S)>>,
    /// The reduced matrix's entries, boundary local indices, in row-major order.
    reduced: Vec<(usize, usize, S)>,
    boundary: usize,
}

/// Each unknown's local index in `set`, or `None` if it is not in it.
fn locals(n: usize, set: &[usize]) -> Vec<Option<usize>> {
    let mut out = vec![None; n];
    for (k, &i) in set.iter().enumerate() {
        if let Some(slot) = out.get_mut(i) {
            *slot = Some(k);
        }
    }
    out
}

impl<S: Scalar> Schur<S> {
    /// Eliminates `interior` from the `n`-unknown matrix `entries` (row, column, value; repeated entries add),
    /// keeping `boundary`. Every unknown should be in one of the two; one in neither is dropped.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if the interior's own matrix cannot be factorised.
    pub fn eliminate(
        n: usize,
        entries: &[(usize, usize, S)],
        (interior, boundary): (&[usize], &[usize]),
    ) -> Result<Self, SolveError> {
        let (inner, outer) = (locals(n, interior), locals(n, boundary));
        let at = |map: &[Option<usize>], i: usize| map.get(i).copied().flatten();
        let mut pairs = Vec::new();
        let (mut y_ib, mut y_bi) = (vec![Vec::new(); interior.len()], vec![Vec::new(); boundary.len()]);
        let mut y_bb: Vec<(usize, usize, S)> = Vec::new();
        let mut y_ii: Vec<(usize, usize, S)> = Vec::new();
        for &(r, c, v) in entries {
            match ((at(&inner, r), at(&outer, r)), (at(&inner, c), at(&outer, c))) {
                ((Some(a), _), (Some(b), _)) => {
                    pairs.push((a, b));
                    y_ii.push((a, b, v));
                }
                ((Some(a), _), (_, Some(b))) => y_ib.get_mut(a).into_iter().for_each(|row| row.push((b, v))),
                ((_, Some(a)), (Some(b), _)) => y_bi.get_mut(a).into_iter().for_each(|row| row.push((b, v))),
                ((_, Some(a)), (_, Some(b))) => y_bb.push((a, b, v)),
                _ => {}
            }
        }
        for k in 0..interior.len() {
            pairs.push((k, k));
        }
        let mut lu_ii = Lu::symbolic(interior.len(), &pairs);
        for &(a, b, v) in &y_ii {
            lu_ii.add(a, b, v);
        }
        lu_ii.factor()?;
        // Y_red = Y_bb − Y_bi Z with Z = Y_ii⁻¹ Y_ib, a column of Z for each boundary unknown.
        let mut dense = vec![S::ZERO; boundary.len() * boundary.len()];
        let index = |r: usize, c: usize| r * boundary.len() + c;
        for (a, b, v) in y_bb {
            if let Some(d) = dense.get_mut(index(a, b)) {
                *d += v;
            }
        }
        let (mut column, mut scratch) = (vec![S::ZERO; interior.len()], Vec::new());
        for j in 0..boundary.len() {
            column.iter_mut().for_each(|x| *x = S::ZERO);
            for (row, slot) in y_ib.iter().zip(column.iter_mut()) {
                for &(b, v) in row {
                    if b == j {
                        *slot += v;
                    }
                }
            }
            if column.iter().all(|&x| x == S::ZERO) {
                continue;
            }
            lu_ii.solve_using(&mut column, &mut scratch);
            for (r, row) in y_bi.iter().enumerate() {
                let mut sum = S::ZERO;
                for &(k, v) in row {
                    sum += v * column.get(k).copied().unwrap_or(S::ZERO);
                }
                if let Some(d) = dense.get_mut(index(r, j)) {
                    *d -= sum;
                }
            }
        }
        let reduced = (0..boundary.len())
            .flat_map(|r| (0..boundary.len()).map(move |c| (r, c)))
            .filter_map(|(r, c)| dense.get(index(r, c)).filter(|v| **v != S::ZERO).map(|&v| (r, c, v)))
            .collect();
        Ok(Self { lu_ii, y_ib, y_bi, reduced, boundary: boundary.len() })
    }

    /// The reduced matrix's entries, `(row, column, value)` in the boundary's local indices.
    #[must_use]
    pub fn reduced(&self) -> &[(usize, usize, S)] {
        &self.reduced
    }

    /// The boundary's injection `I_red = I_b − Y_bi Y_ii⁻¹ I_i`, from the boundary's and the interior's injections in
    /// their local orders.
    #[must_use]
    pub fn injection(&self, i_b: &[S], i_i: &[S]) -> Vec<S> {
        let (mut z, mut scratch) = (i_i.to_vec(), Vec::new());
        self.lu_ii.solve_using(&mut z, &mut scratch);
        (0..self.boundary)
            .map(|r| {
                let mut v = i_b.get(r).copied().unwrap_or(S::ZERO);
                for &(k, y) in self.y_bi.get(r).map_or(&[][..], |row| row.as_slice()) {
                    v -= y * z.get(k).copied().unwrap_or(S::ZERO);
                }
                v
            })
            .collect()
    }

    /// The interior's values `x_i = Y_ii⁻¹ (I_i − Y_ib x_b)` from the boundary's solution and the interior's
    /// injections.
    #[must_use]
    pub fn restore(&self, x_b: &[S], i_i: &[S]) -> Vec<S> {
        let mut rhs: Vec<S> = self
            .y_ib
            .iter()
            .enumerate()
            .map(|(k, row)| {
                let mut v = i_i.get(k).copied().unwrap_or(S::ZERO);
                for &(b, y) in row {
                    v -= y * x_b.get(b).copied().unwrap_or(S::ZERO);
                }
                v
            })
            .collect();
        let mut scratch = Vec::new();
        self.lu_ii.solve_using(&mut rhs, &mut scratch);
        rhs
    }
}
