//! The small dense solves of the semi-smooth Newton step: a closed-form 3×3 and the Levenberg–Marquardt normal
//! equations by Cholesky.

/// Direct closed-form 3×3 linear solve `a * x = -rhs` (for 1-active-point patches).
#[inline(always)]
pub(super) fn solve_3x3<const D: usize>(a: &[[f64; D]; D], rhs: &[f64; D]) -> Option<[f64; D]> {
    let g = |r: usize, c: usize| a.get(r).and_then(|row| row.get(c)).copied().unwrap_or(0.0);
    let (a00, a01, a02) = (g(0, 0), g(0, 1), g(0, 2));
    let (a10, a11, a12) = (g(1, 0), g(1, 1), g(1, 2));
    let (a20, a21, a22) = (g(2, 0), g(2, 1), g(2, 2));
    let c00 = a11 * a22 - a12 * a21;
    let c01 = a12 * a20 - a10 * a22;
    let c02 = a10 * a21 - a11 * a20;
    let det = a00 * c00 + a01 * c01 + a02 * c02;
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let inv = -1.0 / det;
    let (b0, b1, b2) = (rhs.first().copied()?, rhs.get(1).copied()?, rhs.get(2).copied()?);
    let x0 = (c00 * b0 + (a02 * a21 - a01 * a22) * b1 + (a01 * a12 - a02 * a11) * b2) * inv;
    let x1 = (c01 * b0 + (a00 * a22 - a02 * a20) * b1 + (a02 * a10 - a00 * a12) * b2) * inv;
    let x2 = (c02 * b0 + (a01 * a20 - a00 * a21) * b1 + (a00 * a11 - a01 * a10) * b2) * inv;
    if !x0.is_finite() || !x1.is_finite() || !x2.is_finite() {
        return None;
    }
    let mut out = [0.0; D];
    if let Some(s) = out.get_mut(0) {
        *s = x0;
    }
    if let Some(s) = out.get_mut(1) {
        *s = x1;
    }
    if let Some(s) = out.get_mut(2) {
        *s = x2;
    }
    Some(out)
}

/// Solves the SPD Levenberg–Marquardt normal equations `(Jᵀ J + lm I) x = −Jᵀ rhs` (`dim × dim`) via Cholesky `L Lᵀ`.
pub(super) fn solve_lm<const D: usize>(dim: usize, j: &[[f64; D]; D], rhs: &[f64; D], lm: f64) -> Option<[f64; D]> {
    let mut a = [[0.0; D]; D];
    let mut g = [0.0; D];
    for r in 0..dim {
        let Some(jr) = j.get(r) else { continue };
        let fr = rhs.get(r).copied().unwrap_or(0.0);
        for c in 0..dim {
            let jrc = jr.get(c).copied().unwrap_or(0.0);
            if jrc == 0.0 {
                continue;
            }
            if let Some(gc) = g.get_mut(c) {
                *gc -= jrc * fr;
            }
            if let Some(ac) = a.get_mut(c) {
                for (dst, &jrk) in ac.iter_mut().zip(jr).take(c + 1) {
                    *dst += jrc * jrk;
                }
            }
        }
    }
    let mut max_diag = 0.0_f64;
    for i in 0..dim {
        max_diag = max_diag.max(a.get(i).and_then(|r| r.get(i)).copied().unwrap_or(0.0));
    }
    let damp = lm * max_diag.max(1.0);
    for i in 0..dim {
        if let Some(diag) = a.get_mut(i).and_then(|r| r.get_mut(i)) {
            *diag += damp;
        }
    }

    // In-place lower-triangular Cholesky `A = L Lᵀ`.
    let mut l = [[0.0; D]; D];
    for i in 0..dim {
        for col in 0..=i {
            let mut sum = a.get(i).and_then(|r| r.get(col)).copied().unwrap_or(0.0);
            if let (Some(li), Some(lc)) = (l.get(i), l.get(col)) {
                for (&lik, &lck) in li.iter().zip(lc).take(col) {
                    sum -= lik * lck;
                }
            }
            if i == col {
                if !sum.is_finite() || sum <= 1e-18 {
                    return None;
                }
                if let Some(s) = l.get_mut(i).and_then(|r| r.get_mut(i)) {
                    *s = sum.sqrt();
                }
            } else {
                let lcc = l.get(col).and_then(|r| r.get(col)).copied()?;
                if let Some(s) = l.get_mut(i).and_then(|r| r.get_mut(col)) {
                    *s = sum / lcc;
                }
            }
        }
    }

    // Forward solve `L y = g`, then backward solve `Lᵀ x = y`.
    let mut y = [0.0; D];
    for i in 0..dim {
        let mut sum = g.get(i).copied()?;
        if let Some(li) = l.get(i) {
            for (&lik, &yk) in li.iter().zip(&y).take(i) {
                sum -= lik * yk;
            }
        }
        let lii = l.get(i).and_then(|r| r.get(i)).copied()?;
        if let Some(yi) = y.get_mut(i) {
            *yi = sum / lii;
        }
    }
    let mut x = [0.0; D];
    for i in (0..dim).rev() {
        let mut sum = y.get(i).copied()?;
        for k in (i + 1)..dim {
            let lki = l.get(k).and_then(|r| r.get(i)).copied()?;
            let xk = x.get(k).copied()?;
            sum -= lki * xk;
        }
        let lii = l.get(i).and_then(|r| r.get(i)).copied()?;
        let val = sum / lii;
        if !val.is_finite() {
            return None;
        }
        if let Some(xi) = x.get_mut(i) {
            *xi = val;
        }
    }
    Some(x)
}
