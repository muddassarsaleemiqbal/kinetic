//! Where a symmetric pattern's factors have their entries, fill-in included.

/// The rows of the factors of an `n`-unknown matrix with entries at `pairs` (original indices), eliminated in the
/// order `pos` gives (`pos[i]` the position of unknown `i`), the pattern kept symmetric: each row's columns
/// (positions, ascending) as `(row_start, cols, diag)`, `diag[k]` where row `k`'s diagonal is in `cols`.
///
/// Row `k`'s upper part is column `k` of `L`, found from the elimination tree (Liu, *The role of elimination trees
/// in sparse factorization*, SIAM J. Matrix Anal. Appl. 11(1), 1990, section 3): the matrix's own entries right of
/// the diagonal, joined with each child's upper part less the child's parent itself, `k`; the parent of `k` is its
/// upper part's first column. Each child is merged once, so the work is in proportion to the factors' entries. The
/// lower part of each row is the upper part's transpose. It is the pattern Gaussian elimination fills, entry for
/// entry.
pub(super) fn fill(n: usize, pairs: &[(usize, usize)], pos: &[usize]) -> (Vec<usize>, Vec<usize>, Vec<usize>) {
    let at = |i: usize| pos.get(i).copied().filter(|&p| p < n);
    let mut upper: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b) in pairs {
        if let (Some(ra), Some(rb)) = (at(a), at(b)) {
            let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
            if lo != hi
                && let Some(r) = upper.get_mut(lo)
            {
                r.push(hi);
            }
        }
    }
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); n];
    for k in 0..n {
        let mut row = upper.get_mut(k).map(core::mem::take).unwrap_or_default();
        for &c in children.get(k).map_or(&[][..], Vec::as_slice) {
            row.extend(upper.get(c).map_or(&[][..], |r| r.get(1..).unwrap_or(&[])).iter().copied());
        }
        row.sort_unstable();
        row.dedup();
        if let Some(&parent) = row.first()
            && let Some(kids) = children.get_mut(parent)
        {
            kids.push(k);
        }
        if let Some(slot) = upper.get_mut(k) {
            *slot = row;
        }
    }
    let mut lower: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (c, row) in upper.iter().enumerate() {
        for &j in row {
            if let Some(l) = lower.get_mut(j) {
                l.push(c);
            }
        }
    }
    let total = n + 2 * upper.iter().map(Vec::len).sum::<usize>();
    let (mut row_start, mut cols, mut diag) =
        (Vec::with_capacity(n + 1), Vec::with_capacity(total), Vec::with_capacity(n));
    for (k, (l, u)) in lower.iter().zip(&upper).enumerate() {
        row_start.push(cols.len());
        cols.extend_from_slice(l);
        diag.push(cols.len());
        cols.push(k);
        cols.extend_from_slice(u);
    }
    row_start.push(cols.len());
    (row_start, cols, diag)
}
