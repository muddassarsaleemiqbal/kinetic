//! Small dense solves for the joint rows' blocks: a symmetric semidefinite matrix stored row-major, factorised as
//! `L D Lᵀ` with dependent rows dropped, and the least of its answers.

/// A pivot below this fraction of its row's diagonal with its bodies free marks the row as dependent on the rows
/// before it and the trees' joints: within about a milliradian of their span (see [`solve_symmetric`]).
pub(super) const DEPENDENT: f64 = 1e-6;

/// A row's `reference` that marks it soft (see [`solve_symmetric`]).
pub(crate) const SOFT: f64 = -1.0;

/// A soft row's pivot below this fraction of its own diagonal is rounding: its compliance is lost in its diagonal's
/// last digits.
pub(super) const SOFT_ROUNDING: f64 = 1e-12;

/// A square matrix stored row-major, read without panicking.
pub(super) fn at(m: &[f64], n: usize, i: usize, j: usize) -> f64 {
    m.get(i * n + j).copied().unwrap_or(0.0)
}

/// The product of `a` and `b`, as far as the shorter goes, in four sums side by side added at the end: the same on every
/// machine, and four times as fast as one sum, whose every addition waits for the one before.
pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len().min(b.len());
    let (a, b) = (a.get(..n).unwrap_or(&[]), b.get(..n).unwrap_or(&[]));
    let (((a, last_a), (b, last_b)), mut sums) = ((a.as_chunks::<4>(), b.as_chunks::<4>()), [0.0_f64; 4]);
    for (x, y) in a.iter().zip(b) {
        for ((s, x), y) in sums.iter_mut().zip(x).zip(y) {
            *s += x * y;
        }
    }
    let rest: f64 = last_a.iter().zip(last_b).map(|(x, y)| x * y).sum();
    let [s0, s1, s2, s3] = sums;
    (s0 + s1) + (s2 + s3) + rest
}

/// Each row of `m` (row-major, `x.len()` wide) on `x`: its terms' sum, and the sum of their sizes. Each row's terms are added in
/// their order, so it is the sum of the row alone to the last bit; four rows go side by side, or each addition waits for
/// the one before.
pub(super) fn products(m: &[f64], x: &[f64]) -> Vec<(f64, f64)> {
    let n = x.len().max(1);
    let mut out = Vec::with_capacity(m.len() / n);
    let mut fours = m.chunks_exact(4 * n);
    for four in &mut fours {
        let (ab, cd) = four.split_at(2 * n);
        let ((a, b), (c, d)) = (ab.split_at(n), cd.split_at(n));
        let (mut sums, mut sizes) = ([0.0_f64; 4], [0.0_f64; 4]);
        for ((((&x, a), b), c), d) in x.iter().zip(a).zip(b).zip(c).zip(d) {
            for ((sum, size), v) in sums.iter_mut().zip(&mut sizes).zip([a * x, b * x, c * x, d * x]) {
                *sum += v;
                *size += v.abs();
            }
        }
        out.extend(sums.into_iter().zip(sizes));
    }
    for row in fours.remainder().chunks_exact(n) {
        out.push(row.iter().zip(x).fold((0.0, 0.0), |(sum, size), (a, x)| (sum + a * x, size + (a * x).abs())));
    }
    out
}

/// Solves `m x = rhs` in place for a symmetric positive semidefinite `m` (row-major; only its lower triangle is
/// read) by the `L D Lᵀ` factorisation with symmetric pivoting (Golub & Van Loan, *Matrix Computations*, 4th ed.,
/// algorithm 4.1.2 and section 4.2.8): half the work of Gaussian elimination, and stable without row exchanges for
/// such a matrix. The factorisation is done in `m`'s own storage, whose lower triangle is left holding it: no copy of
/// the matrix is made.
///
/// A row that depends on those before it has its unknown set to zero and its equation dropped. Its pivot is what
/// is left of its diagonal once the earlier rows are taken out. Measured against `reference`, the row's diagonal
/// with its bodies free (as if no joint of their trees held them), the ratio is the squared sine of the angle
/// between the row and the span of the earlier rows and of the trees' own joints, in the metric of the bodies'
/// masses (Golub & Van Loan, section 5.4.1; a tree's joints are constraints eliminated into its coordinates,
/// Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 8.1). Below [`DEPENDENT`] the row is dependent to
/// within rounding and the geometry's own error.
/// - Four taut slings converging on a hook are such a set: their tensions can balance with no net load (a
///   self-stress), so the last loop row's ratio was 1.6e-9. Kept, it carried impulses of 5e7 N·s along the
///   self-stress, which cancel only while the geometry stays exactly as it was solved, and the load blew up a
///   substep later.
/// - The pin closing a planar linkage is another: its row out of the plane is held by the linkage's own hinges, so
///   its diagonal is only rounding, and measured against that diagonal itself it looked independent. Kept, it
///   carried 1e5 to 1e6 N·s on scene A's knuckle cylinders, and the arms blew up (#58; `kn-physics` test
///   `a_planar_linkage_carries_no_load_out_of_its_plane`).
///
/// **Pivoting.** Which row is dependent is a property of the set, not of one row: a pin's linear rows lie along the
/// world's axes, and where its linkage's plane is a few milliradians off them, the dependent direction is a mix of
/// them. Factorised in the rows' order, the first of them nearly along it was kept, its pivot the squared sine of
/// the misalignment (1e-6 at a milliradian), and a later row in the plane was dropped in its stead; that kept row's
/// rounding-sized error then became an impulse, or a projection's displacement, a million times larger (a crane's
/// wheel station flew hundreds of metres in one step, #61). So each step factorises the remaining row whose pivot is
/// the largest share of its `reference` (rank-revealing pivoting; Higham, *Accuracy and Stability of Numerical
/// Algorithms*, 2nd ed., section 10.3): the most independent rows come first, and what is left once the
/// largest share falls below [`DEPENDENT`] is the dependent combination, every row of it dropped. Ties keep the rows'
/// order, so the factorisation is the same on any thread.
///
/// **Soft rows.** A row whose `reference` is below zero ([`SOFT`]) has a compliance of its own on its diagonal (a
/// compliant coupling's, `kn-articulation`'s `Compliant`), which no other row's dependence takes away: it is factorised
/// after every independent rigid row, so a rigid row it overlaps (a stop on the joint its rows act on) is judged
/// against the rigid rows alone and keeps its pivot, and it is dropped only where its pivot is rounding of its own
/// diagonal. A compliant coupling has more rows than joints (a cylinder's two chambers on its one slider), so its
/// rows' parts in `A` are dependent; its compliance alone decides how they share, and only their sum moves the joints.
///
/// Where rows were dropped the answer is not unique: any multiple of a self-stress may be added. The one returned
/// is the least (minimum-norm) answer, which shares a self-stress evenly as equally stiff slings do: setting the
/// dropped row's unknown to zero instead loaded one sling of four twice as hard as the others, and the choice
/// jumped from step to step. `false` only if the matrix is not finite.
#[must_use]
pub fn solve_symmetric(m: &mut [f64], rhs: &mut [f64], reference: &[f64], n: usize) -> bool {
    // A matrix too short for `n × n` reads its missing entries as zero, as a copy into a full one would hold them.
    let factor = match m.get_mut(..n * n) {
        Some(storage) => Factor::factorise(storage, reference, n).map(|f| f.solve(rhs)),
        None => Factor::new(m, reference, n).map(|f| f.solve(rhs)),
    };
    factor.is_some()
}

/// A symmetric semidefinite matrix factorised once, as [`solve_symmetric`] factorises it, to solve for many
/// right-hand sides: its pivoted `L D Lᵀ` (`s`, below the diagonal, in the pivots' order), its kept pivots `d` (zero
/// for a dropped row), the permutation `order` and an orthonormal basis of the null vectors its dropped rows leave
/// (for the least-norm answer, [`null_basis`]). Each solve is then two triangular substitutions and the projection,
/// `O(n²)`, against the factorisation's `O(n³)`.
#[derive(Clone, Debug, Default)]
pub(crate) struct Factor<S = Vec<f64>> {
    n: usize,
    s: S,
    d: Vec<f64>,
    order: Vec<usize>,
    nulls: Vec<Vec<f64>>,
}

impl Factor {
    /// Factorises `m` (row-major; only its lower triangle is read), its rows measured against `reference` for
    /// dependence (see [`solve_symmetric`]); `None` if `m` is not finite.
    pub(super) fn new(m: &[f64], reference: &[f64], n: usize) -> Option<Self> {
        let mut s = vec![0.0; n * n];
        for i in 0..n {
            for j in 0..=i {
                if let Some(slot) = s.get_mut(i * n + j) {
                    *slot = at(m, n, i, j);
                }
            }
        }
        Self::factorise(s, reference, n)
    }
}

impl<S: AsRef<[f64]> + AsMut<[f64]>> Factor<S> {
    /// Factorises the matrix held in `storage` (row-major, `n × n`; only its lower triangle is read) in place, as
    /// [`Factor::new`] factorises a copy: its lower triangle becomes `L`, permuted, and its upper triangle is neither
    /// read nor written. `None` if the lower triangle is not finite.
    pub(super) fn factorise(mut storage: S, reference: &[f64], n: usize) -> Option<Self> {
        let s = storage.as_mut();
        for i in 0..n {
            if (0..=i).any(|j| !at(s, n, i, j).is_finite()) {
                return None;
            }
        }
        // What is rounding is measured against the rows as their bodies make them, not against a compliance on one's
        // diagonal: a row next to nothing holds (1e-6 N·m/rad: 1e11 a N·s² there) made every other row's pivot under 0.1
        // look like rounding, and a car's damper went unsolved in every few steps (decisions §773).
        let scale = (0..n)
            .map(|i| match reference.get(i).copied().unwrap_or(0.0) {
                r if r > 0.0 => at(s, n, i, i).abs().min(r),
                _ => at(s, n, i, i).abs(),
            })
            .fold(0.0, kn_math::det::max);
        let tiny = kn_math::det::max(scale * 1e-12, f64::MIN_POSITIVE * 1e10);
        // The lower triangle (the matrix is symmetric), permuted as the pivots are chosen: `order[k]` is the row in
        // place `k`. The upper triangle is never read.
        let mut order: Vec<usize> = (0..n).collect();
        let share = |s: &[f64], order: &[usize], k: usize| {
            let r = order.get(k).and_then(|&o| reference.get(o)).copied().unwrap_or(0.0);
            let p = at(s, n, k, k);
            if p < tiny { 0.0 } else { p / kn_math::det::max(r, p) }
        };
        let mut d = vec![0.0; n];
        // Column j below the diagonal as it stood before its row's elimination, kept for the rows after it.
        let mut col = vec![0.0; n];
        let soft = |order: &[usize], k: usize| order.get(k).and_then(|&o| reference.get(o)).is_some_and(|&r| r < 0.0);
        // Each soft row's own diagonal, by row (none where there is no soft row).
        let own: Vec<f64> =
            if reference.iter().any(|&r| r < 0.0) { (0..n).map(|i| at(s, n, i, i)).collect() } else { Vec::new() };
        for j in 0..n {
            // The remaining rigid row whose pivot is the largest share of its reference (the first of equals), each
            // share found once (spike `blocks`: the same choice as finding the best's again at every comparison). The
            // first of them starts the search, as row `j`'s own share did before soft rows: a NaN share is never
            // passed, and never replaces it (the round 18 review, nit 3: started from −∞, a NaN at `j` gave way to
            // the next finite share).
            let mut best: Option<(usize, f64)> = None;
            for k in j..n {
                if soft(&order, k) {
                    continue;
                }
                let score = share(s, &order, k);
                if best.is_none_or(|(_, high)| score > high) {
                    best = Some((k, score));
                }
            }
            let rigid = best.map(|(k, _)| k).filter(|&k| {
                let dk = at(s, n, k, k);
                let r = order.get(k).and_then(|&o| reference.get(o)).copied().unwrap_or(0.0);
                !(dk < tiny || dk < DEPENDENT * r)
            });
            // Every rigid row left is dependent (none has a larger share, and eliminating more only lowers them): the
            // soft rows left come next, the largest pivot first, and then the factorisation ends.
            let pick = rigid.or_else(|| {
                let mut most: Option<(usize, f64)> = None;
                for k in (j..n).filter(|&k| soft(&order, k)) {
                    let dk = at(s, n, k, k);
                    if most.is_none_or(|(_, m)| dk > m) {
                        most = Some((k, dk));
                    }
                }
                most.filter(|&(k, dk)| {
                    let diagonal = order.get(k).and_then(|&o| own.get(o)).copied().unwrap_or(0.0);
                    dk > f64::MIN_POSITIVE * 1e10 && dk >= SOFT_ROUNDING * diagonal
                })
                .map(|(k, _)| k)
            });
            let Some(best) = pick else { break };
            if best != j {
                swap_lower(s, n, j, best);
                order.swap(j, best);
            }
            let dj = at(s, n, j, j);
            if let Some(slot) = d.get_mut(j) {
                *slot = dj;
            }
            // Row by row below the pivot: its entry in column j kept and divided into L's, and the row's trailing part
            // loses the outer product. A row's elimination touches only its own entries past column j, so each reads
            // the column as it stood, in the same order of operations as before.
            for (k, row) in s.chunks_exact_mut(n).enumerate().skip(j + 1) {
                let Some(&v) = row.get(j) else { continue };
                if let Some(c) = col.get_mut(k) {
                    *c = v;
                }
                let l = v / dj;
                // A row the pivot's does not reach loses nothing: a block of many parts on one shaft is mostly such rows.
                if v != 0.0 {
                    let (Some(trail), Some(c)) = (row.get_mut(j + 1..=k), col.get(j + 1..=k)) else { continue };
                    for (x, &ck) in trail.iter_mut().zip(c) {
                        *x -= l * ck;
                    }
                }
                if let Some(slot) = row.get_mut(j) {
                    *slot = l;
                }
            }
        }
        let nulls = null_basis(s, &d, n);
        Some(Factor { n, s: storage, d, order, nulls })
    }
}

impl<S: AsRef<[f64]>> Factor<S> {
    /// Whether it dropped a row.
    pub(super) fn drops(&self) -> bool {
        kept_first(&self.d) < self.n
    }

    /// An orthonormal basis of the null space its dropped rows leave, each vector in the rows' own order: with every
    /// row dropped (all of them rounding), each row's unit vector.
    pub(super) fn null_vectors(&self) -> Vec<Vec<f64>> {
        let n = self.n;
        if !self.drops() {
            return Vec::new();
        }
        if self.d.iter().all(|&d| d == 0.0) {
            return (0..n).map(|i| (0..n).map(|k| if k == i { 1.0 } else { 0.0 }).collect()).collect();
        }
        self.nulls
            .iter()
            .map(|v| {
                let mut out = vec![0.0; n];
                for (&o, &x) in self.order.iter().zip(v) {
                    if let Some(slot) = out.get_mut(o) {
                        *slot = x;
                    }
                }
                out
            })
            .collect()
    }

    /// Solves for `rhs` in place: the least answer of the factorised system, a dropped row's equation left out.
    ///
    /// `L`'s rows are walked as they lie in memory both ways: inward by their products with what is known, outward by taking
    /// each unknown found out of those before it (Golub & Van Loan, algorithms 3.1.1 and 3.1.4).
    pub(super) fn solve(&self, rhs: &mut [f64]) {
        let (n, s, kept) = (self.n, self.s.as_ref(), kept_first(&self.d));
        // The right-hand side in the pivots' order; L z = b, then x = D⁻¹ z, then Lᵀ x; a dropped row's unknown is zero.
        let mut x: Vec<f64> = self.order.iter().map(|&o| rhs.get(o).copied().unwrap_or(0.0)).collect();
        for (i, row) in s.chunks_exact(n.max(1)).enumerate().take(kept) {
            let (done, rest) = x.split_at_mut(i);
            if let Some(slot) = rest.first_mut() {
                *slot -= dot(row, done);
            }
        }
        for (xi, &dk) in x.iter_mut().zip(&self.d) {
            *xi = if dk != 0.0 { *xi / dk } else { 0.0 };
        }
        outward(s, n, x.get_mut(..kept).unwrap_or(&mut []));
        // The least answer: x ← x − V Vᵀ x over the orthonormal null basis.
        for b in &self.nulls {
            let p = dot(&x, b);
            for (a, c) in x.iter_mut().zip(b) {
                *a -= p * c;
            }
        }
        for (&o, &xi) in self.order.iter().zip(&x) {
            if let Some(slot) = rhs.get_mut(o) {
                *slot = xi;
            }
        }
    }
}

/// How many rows were kept: the first, as the pivots were chosen, every row after them dropped ([`Factor::factorise`]).
fn kept_first(d: &[f64]) -> usize {
    d.iter().take_while(|&&dk| dk != 0.0).count()
}

/// Solves `Lᵀ x = x` in place for the first `x.len()` rows of the factor `l`, `n` wide.
fn outward(l: &[f64], n: usize, x: &mut [f64]) {
    for i in (0..x.len()).rev() {
        let (before, rest) = x.split_at_mut(i);
        let (Some(&xi), Some(row)) = (rest.first(), l.get(i * n..)) else { continue };
        for (b, l) in before.iter_mut().zip(row) {
            *b -= l * xi;
        }
    }
}

/// Swaps rows and columns `a` and `b` (`a < b`) of a symmetric `n × n` matrix kept in its lower triangle (row-major):
/// the rows of `L` already factorised before `a`, the crossing part between them, the columns after `b`, and the two
/// diagonals; `(b, a)` is its own mirror and stays. The same lower triangle as swapping the full matrix's rows and
/// columns (Golub & Van Loan, section 4.2.8).
fn swap_lower(s: &mut [f64], n: usize, a: usize, b: usize) {
    let swap = |s: &mut [f64], x: usize, y: usize| {
        if let (Some(&vx), Some(&vy)) = (s.get(x), s.get(y)) {
            if let Some(slot) = s.get_mut(x) {
                *slot = vy;
            }
            if let Some(slot) = s.get_mut(y) {
                *slot = vx;
            }
        }
    };
    for c in 0..a {
        swap(s, a * n + c, b * n + c);
    }
    for c in a + 1..b {
        swap(s, c * n + a, b * n + c);
    }
    for r in b + 1..n {
        swap(s, r * n + a, r * n + b);
    }
    swap(s, a * n + a, b * n + b);
}

/// The null vectors the dropped rows leave, orthonormal, for the solution of least norm (Golub & Van Loan, section
/// 5.5.1, by the normal equations of the small null space): `x ← x − V Vᵀ x` takes them from a solution whose dropped
/// rows' unknowns are zero. A dropped row `j` depends on the kept rows `K` before it, `J_j = Σ cₖ Jₖ`, so `v = (−c, 1,
/// 0)` is a null vector: `A v = 0` on every row. With `A_KK = L D Lᵀ` and row `j` of `L` holding `L_jK`, `c = L_KK⁻ᵀ
/// L_jKᵀ`, one back substitution.
fn null_basis(m: &[f64], d: &[f64], n: usize) -> Vec<Vec<f64>> {
    let kept = kept_first(d);
    if kept == n || kept == 0 {
        return Vec::new();
    }
    // Gram-Schmidt on V (its columns are independent: each is 1 on its own dropped row and 0 on the others).
    let mut basis: Vec<Vec<f64>> = Vec::with_capacity(n - kept);
    for (j, row) in m.chunks_exact(n).enumerate().take(n).skip(kept) {
        let mut v = vec![0.0; n];
        for (slot, l) in v.iter_mut().zip(row).take(kept) {
            *slot = -l;
        }
        outward(m, n, v.get_mut(..kept).unwrap_or(&mut []));
        if let Some(slot) = v.get_mut(j) {
            *slot = 1.0;
        }
        for b in &basis {
            let p = dot(&v, b);
            for (a, c) in v.iter_mut().zip(b) {
                *a -= p * c;
            }
        }
        let norm = kn_math::det::sqrt(dot(&v, &v));
        if norm > 0.0 && norm.is_finite() {
            for a in &mut v {
                *a /= norm;
            }
            basis.push(v);
        }
    }
    basis
}

#[cfg(test)]
mod tests;
