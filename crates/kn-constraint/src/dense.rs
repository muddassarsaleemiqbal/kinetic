//! Small dense solves for the joint rows' blocks: a symmetric semidefinite matrix stored row-major, factorised as
//! `L D Lᵀ` with dependent rows dropped, and the least of its answers.

/// A pivot below this fraction of its row's diagonal with its bodies free marks the row as dependent on the rows
/// before it and the trees' joints: within about a milliradian of their span (see [`solve_symmetric`]).
pub(super) const DEPENDENT: f64 = 1e-6;

/// A square matrix stored row-major, read without panicking.
pub(super) fn at(m: &[f64], n: usize, i: usize, j: usize) -> f64 {
    m.get(i * n + j).copied().unwrap_or(0.0)
}

/// Solves `m x = rhs` in place for a symmetric positive semidefinite `m` (row-major; only its lower triangle is
/// read) by the `L D Lᵀ` factorisation (Golub & Van Loan, *Matrix Computations*, 4th ed., algorithm 4.1.2): half
/// the work of Gaussian elimination, and stable without pivoting for such a matrix.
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
/// Where rows were dropped the answer is not unique: any multiple of a self-stress may be added. The one returned
/// is the least (minimum-norm) answer, which shares a self-stress evenly as equally stiff slings do: setting the
/// dropped row's unknown to zero instead loaded one sling of four twice as hard as the others, and the choice
/// jumped from step to step. `false` only if the matrix is not finite.
pub(super) fn solve_symmetric(m: &mut [f64], rhs: &mut [f64], reference: &[f64], n: usize) -> bool {
    let scale = (0..n).map(|i| at(m, n, i, i).abs()).fold(0.0, kn_math::det::max);
    let tiny = kn_math::det::max(scale * 1e-12, f64::MIN_POSITIVE * 1e10);
    let mut d = vec![0.0; n];
    let mut column = vec![0.0; n];
    for j in 0..n {
        let dj = at(m, n, j, j);
        if !dj.is_finite() {
            return false;
        }
        if dj < tiny || dj < DEPENDENT * reference.get(j).copied().unwrap_or(0.0) {
            continue;
        }
        if let Some(slot) = d.get_mut(j) {
            *slot = dj;
        }
        // Column j below the diagonal, before it is scaled into L, updates the trailing lower triangle.
        for i in j + 1..n {
            if let Some(slot) = column.get_mut(i) {
                *slot = at(m, n, i, j);
            }
        }
        for i in j + 1..n {
            let ci = column.get(i).copied().unwrap_or(0.0);
            if ci == 0.0 {
                continue;
            }
            let l = ci / dj;
            if let (Some(row), Some(col)) = (m.get_mut(i * n + j + 1..=i * n + i), column.get(j + 1..=i)) {
                for (v, &c) in row.iter_mut().zip(col) {
                    *v -= l * c;
                }
            }
            if let Some(slot) = m.get_mut(i * n + j) {
                *slot = l;
            }
        }
    }
    // L z = rhs, then x = D⁻¹ z, then Lᵀ x; a dropped row's unknown is zero and takes no part.
    for i in 0..n {
        let z: f64 = (0..i)
            .filter(|&k| d.get(k).is_some_and(|&dk| dk != 0.0))
            .map(|k| at(m, n, i, k) * rhs.get(k).copied().unwrap_or(0.0))
            .sum();
        if let Some(slot) = rhs.get_mut(i) {
            *slot -= z;
        }
    }
    for (x, &dk) in rhs.iter_mut().zip(&d) {
        *x = if dk != 0.0 { *x / dk } else { 0.0 };
    }
    for i in (0..n).rev() {
        if d.get(i).is_none_or(|&di| di == 0.0) {
            continue;
        }
        let known: f64 = (i + 1..n).map(|k| at(m, n, k, i) * rhs.get(k).copied().unwrap_or(0.0)).sum();
        if let Some(slot) = rhs.get_mut(i) {
            *slot -= known;
        }
    }
    least_norm(m, rhs, &d, n);
    true
}

/// Takes from `x` (a solution of the factorised system, its dropped rows' unknowns zero) its part along the null
/// vectors the dropped rows leave, giving the solution of least norm (Golub & Van Loan, section 5.5.1, by the
/// normal equations of the small null space). A dropped row `j` depends on the kept rows `K` before it, `J_j =
/// Σ cₖ Jₖ`, so `v = (−c, 1, 0)` is a null vector: `A v = 0` on every row. With `A_KK = L D Lᵀ` and row `j` of `L`
/// holding `L_jK`, `c = L_KK⁻ᵀ L_jKᵀ`, one back substitution.
fn least_norm(m: &[f64], x: &mut [f64], d: &[f64], n: usize) {
    let kept = |k: usize| d.get(k).is_some_and(|&dk| dk != 0.0);
    let dropped: Vec<usize> = (0..n).filter(|&j| !kept(j)).collect();
    if dropped.is_empty() || dropped.len() == n {
        return;
    }
    let nulls: Vec<Vec<f64>> = dropped
        .iter()
        .map(|&j| {
            let mut v = vec![0.0; n];
            if let Some(slot) = v.get_mut(j) {
                *slot = 1.0;
            }
            for k in (0..j).rev().filter(|&k| kept(k)) {
                let later: f64 =
                    (k + 1..j).filter(|&i| kept(i)).map(|i| at(m, n, i, k) * v.get(i).copied().unwrap_or(0.0)).sum();
                if let Some(slot) = v.get_mut(k) {
                    *slot = -at(m, n, j, k) - later;
                }
            }
            v
        })
        .collect();
    // x ← x − V (Vᵀ V)⁻¹ Vᵀ x, by Gram-Schmidt on V (its columns are independent: each is 1 on its own dropped row
    // and 0 on the others).
    let mut basis: Vec<Vec<f64>> = Vec::with_capacity(nulls.len());
    for mut v in nulls {
        for b in &basis {
            let p: f64 = v.iter().zip(b).map(|(a, c)| a * c).sum();
            for (a, c) in v.iter_mut().zip(b) {
                *a -= p * c;
            }
        }
        let norm = kn_math::det::sqrt(v.iter().map(|a| a * a).sum());
        if norm > 0.0 && norm.is_finite() {
            for a in &mut v {
                *a /= norm;
            }
            basis.push(v);
        }
    }
    for b in &basis {
        let p: f64 = x.iter().zip(b).map(|(a, c)| a * c).sum();
        for (a, c) in x.iter_mut().zip(b) {
            *a -= p * c;
        }
    }
}
