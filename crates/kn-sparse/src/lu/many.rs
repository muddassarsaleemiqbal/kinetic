//! Several right-hand sides solved in one pass over the factors.

use super::Lu;
use crate::Scalar;

impl<S: Scalar> Lu<S> {
    /// Solves `A x = b` for `K` right-hand sides at once with the last factorisation. `b` holds them unknown by
    /// unknown (original order): `b[i][j]` is unknown `i` of side `j`; it is replaced by `x`. Each side's arithmetic
    /// is [`Lu::solve_using`]'s, in the same order, so each answer is that solve's bit for bit; but every factor is
    /// read once for all of them, and a row's `K` values sit together where the processor works on several at once,
    /// so a large factorisation's solves cost little more for several sides than for one. `y` is scratch.
    pub fn solve_block<const K: usize>(&self, b: &mut [[S; K]], y: &mut Vec<[S; K]>) {
        let n = self.len();
        if b.len() < n {
            return;
        }
        y.clear();
        y.extend(self.perm.iter().map(|&i| b.get(i).copied().unwrap_or([S::ZERO; K])));
        for i in 0..n {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            let (done, rest) = y.split_at_mut(i);
            let Some(row) = rest.first_mut() else { return };
            let mut acc = *row;
            for (&c, &l) in self.cols.get(s..d).unwrap_or(&[]).iter().zip(self.factors.get(s..d).unwrap_or(&[])) {
                let Some(known) = done.get(c) else { continue };
                for (a, &v) in acc.iter_mut().zip(known) {
                    *a -= l * v;
                }
            }
            *row = acc;
        }
        for i in (0..n).rev() {
            let (_, e) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(e);
            let (head, done) = y.split_at_mut(i + 1);
            let Some(row) = head.last_mut() else { return };
            let mut acc = *row;
            let upper = d + 1..e;
            for (&c, &u) in
                self.cols.get(upper.clone()).unwrap_or(&[]).iter().zip(self.factors.get(upper).unwrap_or(&[]))
            {
                let Some(known) = c.checked_sub(i + 1).and_then(|k| done.get(k)) else { continue };
                for (a, &v) in acc.iter_mut().zip(known) {
                    *a -= u * v;
                }
            }
            let inverse = self.inverse.get(i).copied().unwrap_or(S::ZERO);
            *row = acc.map(|a| a * inverse);
        }
        for (k, &i) in self.perm.iter().enumerate() {
            if let (Some(x), Some(&v)) = (b.get_mut(i), y.get(k)) {
                *x = v;
            }
        }
    }
}
