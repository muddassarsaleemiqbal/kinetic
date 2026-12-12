//! The eigenvalues and eigenvectors of a symmetric 3×3 matrix, by the cyclic Jacobi method (Golub and Van Loan,
//! *Matrix Computations*, 4th ed., 2013, section 8.5; the rotation in the stable form of Press et al., *Numerical
//! Recipes*, 3rd ed., 2007, section 11.1). Each rotation zeroes one off-diagonal element; a sweep of the three
//! converges quadratically, and a few sweeps reach rounding. Only arithmetic and `sqrt`, so the same bits everywhere.

use glam::{DMat3, DVec3};

/// Sweeps at most: quadratic convergence reaches rounding in four or five.
const SWEEPS: usize = 32;

/// The eigen-decomposition of the symmetric matrix `m` (its lower triangle is read): the eigenvalues, and the
/// eigenvectors as the columns of a proper rotation (determinant +1) in the same order, so that
/// `m = R diag(λ) Rᵀ`. Not sorted.
#[must_use]
pub fn symmetric_eigen(m: DMat3) -> (DVec3, DMat3) {
    let (mut a00, mut a11, mut a22) = (m.x_axis.x, m.y_axis.y, m.z_axis.z);
    let (mut a01, mut a02, mut a12) = (m.x_axis.y, m.x_axis.z, m.y_axis.z);
    let (mut v0, mut v1, mut v2) = (DVec3::X, DVec3::Y, DVec3::Z);
    let scale = a00.abs() + a11.abs() + a22.abs() + a01.abs() + a02.abs() + a12.abs();
    for _ in 0..SWEEPS {
        let off = a01 * a01 + a02 * a02 + a12 * a12;
        if off <= (f64::EPSILON * scale) * (f64::EPSILON * scale) {
            break;
        }
        rotate([&mut a00, &mut a11, &mut a01], [&mut a02, &mut a12], [&mut v0, &mut v1]);
        rotate([&mut a00, &mut a22, &mut a02], [&mut a01, &mut a12], [&mut v0, &mut v2]);
        rotate([&mut a11, &mut a22, &mut a12], [&mut a01, &mut a02], [&mut v1, &mut v2]);
    }
    let mut r = DMat3::from_cols(v0, v1, v2);
    if r.determinant() < 0.0 {
        r.z_axis = -r.z_axis;
    }
    (DVec3::new(a00, a11, a22), r)
}

/// One Jacobi rotation in the plane `(p, q)` zeroing `a_pq`: `[a_pp, a_qq, a_pq]`, the third index's `[a_rp, a_rq]`,
/// and the eigenvector columns `[v_p, v_q]`.
fn rotate(diag: [&mut f64; 3], other: [&mut f64; 2], v: [&mut DVec3; 2]) {
    let [app, aqq, apq] = diag;
    if *apq == 0.0 {
        return;
    }
    let theta = (*aqq - *app) / (2.0 * *apq);
    let t = theta.signum() / (theta.abs() + crate::det::sqrt(theta * theta + 1.0));
    // A rotation so small that θ² overflows: t ≈ 1 / (2θ).
    let t = if t.is_finite() { t } else { 0.5 / theta };
    let c = 1.0 / crate::det::sqrt(t * t + 1.0);
    let s = t * c;
    *app -= t * *apq;
    *aqq += t * *apq;
    *apq = 0.0;
    let [arp, arq] = other;
    let (rp, rq) = (*arp, *arq);
    *arp = c * rp - s * rq;
    *arq = s * rp + c * rq;
    let [vp, vq] = v;
    let (p, q) = (*vp, *vq);
    *vp = p * c - q * s;
    *vq = p * s + q * c;
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DQuat;

    fn check(m: DMat3) {
        let (l, r) = symmetric_eigen(m);
        let back = r * DMat3::from_diagonal(l) * r.transpose();
        let size = m.x_axis.length() + m.y_axis.length() + m.z_axis.length();
        for (a, b) in [(back.x_axis, m.x_axis), (back.y_axis, m.y_axis), (back.z_axis, m.z_axis)] {
            assert!((a - b).length() <= 1e-14 * size, "{back:?} against {m:?}");
        }
        assert!((r.determinant() - 1.0).abs() < 1e-14);
        let e = (r.transpose() * r - DMat3::IDENTITY).abs();
        assert!(e.x_axis.max_element().max(e.y_axis.max_element()).max(e.z_axis.max_element()) < 1e-14);
    }

    /// A rotated diagonal inertia comes back to its principal moments, and a general symmetric matrix, a
    /// diagonal one, a degenerate one and zero decompose to rounding.
    #[test]
    fn symmetric_matrices_decompose_to_rounding() {
        let r = DMat3::from_quat(DQuat::from_euler(glam::EulerRot::XYZ, 0.3, -1.1, 2.0));
        let m = r * DMat3::from_diagonal(DVec3::new(2.0, 5.0, 11.0)) * r.transpose();
        check(m);
        let (mut l, _) = symmetric_eigen(m);
        let mut v = [l.x, l.y, l.z];
        v.sort_by(f64::total_cmp);
        l = DVec3::from_array(v);
        assert!((l - DVec3::new(2.0, 5.0, 11.0)).abs().max_element() < 1e-13);
        check(DMat3::from_cols(DVec3::new(4.0, 1.0, -2.0), DVec3::new(1.0, 3.0, 0.5), DVec3::new(-2.0, 0.5, 7.0)));
        check(DMat3::from_diagonal(DVec3::new(1.0, 2.0, 3.0)));
        check(r * DMat3::from_diagonal(DVec3::new(3.0, 3.0, 8.0)) * r.transpose());
        check(DMat3::ZERO);
    }
}
