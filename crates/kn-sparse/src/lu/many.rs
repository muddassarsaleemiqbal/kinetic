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

    /// The matrix's inverse between the unknowns `at` (original indices), row-major into `out`: a unit at each, solved and read at all of them. Each
    /// column's arithmetic is [`Lu::solve_at`]'s for that unit, in the same order, so its answer is that solve's bit for bit; the rows on
    /// their paths are found once for all the columns, and eight columns go through the factors together.
    pub fn inverse_at(&self, at: &[usize], out: &mut Vec<S>) {
        const K: usize = 8;
        let m = at.len();
        out.clear();
        out.resize(m * m, S::ZERO);
        let places: Vec<Option<usize>> = at.iter().map(|&i| self.pos.get(i).copied()).collect();
        // The rows on the paths, in order, each found once: a path that meets one found before goes on along it.
        let mut on = vec![false; self.len()];
        let mut rows = Vec::new();
        for &k in places.iter().flatten() {
            let mut next = Some(k);
            while let Some(r) = next {
                match on.get_mut(r) {
                    Some(seen) if !*seen => *seen = true,
                    _ => break,
                }
                rows.push(r);
                next = self.parent(r);
            }
        }
        rows.sort_unstable();
        let mut y = vec![[S::ZERO; K]; self.len()];
        for (block, units) in places.chunks(K).enumerate() {
            for &i in &rows {
                if let Some(v) = y.get_mut(i) {
                    *v = [S::ZERO; K];
                }
            }
            for (j, &k) in units.iter().enumerate() {
                if let Some(v) = k.and_then(|k| y.get_mut(k)).and_then(|v| v.get_mut(j)) {
                    *v = S::ONE;
                }
            }
            for &i in &rows {
                let (s, _) = self.range(i);
                let d = self.diag.get(i).copied().unwrap_or(s);
                self.take_off(&mut y, i, s..d);
            }
            for &i in rows.iter().rev() {
                let (_, e) = self.range(i);
                let d = self.diag.get(i).copied().unwrap_or(e);
                self.take_off(&mut y, i, d + 1..e);
                let inverse = self.inverse.get(i).copied().unwrap_or(S::ZERO);
                if let Some(v) = y.get_mut(i) {
                    *v = v.map(|a| a * inverse);
                }
            }
            for (row, &k) in out.chunks_exact_mut(m.max(1)).zip(&places) {
                let Some(v) = k.and_then(|k| y.get(k)) else { continue };
                for (slot, &x) in row.iter_mut().skip(block * K).zip(v) {
                    *slot = x;
                }
            }
        }
    }

    /// Row `i` of `y` less the factors stored at `range` times the rows they stand for.
    fn take_off<const K: usize>(&self, y: &mut [[S; K]], i: usize, range: core::ops::Range<usize>) {
        let Some(mut acc) = y.get(i).copied() else { return };
        for (&c, &f) in self.cols.get(range.clone()).unwrap_or(&[]).iter().zip(self.factors.get(range).unwrap_or(&[])) {
            let Some(known) = y.get(c) else { continue };
            for (a, &v) in acc.iter_mut().zip(known) {
                *a -= f * v;
            }
        }
        if let Some(v) = y.get_mut(i) {
            *v = acc;
        }
    }
}
