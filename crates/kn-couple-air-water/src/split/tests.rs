//! The split's tests.

use kn_math::{DQuat, DVec3};

use crate::Split;

/// `R diag(λ) Rᵀ` for a 6 × 6 `R` made of two 3-D rotations mixed by a Givens turn between rows 2 and 4.
fn built(values: [f64; 6]) -> Split {
    let a = DQuat::from_rotation_x(0.3) * DQuat::from_rotation_y(-0.7) * DQuat::from_rotation_z(1.1);
    let b = DQuat::from_rotation_x(-0.4) * DQuat::from_rotation_y(0.2) * DQuat::from_rotation_z(0.9);
    let mut r = Split::default();
    for (block, q) in [(0, a), (3, b)] {
        let m = kn_math::DMat3::from_quat(q);
        for i in 0..3 {
            for j in 0..3 {
                r.set(block + i, block + j, m.col(j)[i]);
            }
        }
    }
    let (c, s) = (0.6_f64, 0.8_f64);
    let mut g = Split::default();
    for i in 0..6 {
        g.set(i, i, 1.0);
    }
    g.set(2, 2, c);
    g.set(4, 4, c);
    g.set(2, 4, -s);
    g.set(4, 2, s);
    let mut out = Split::default();
    for i in 0..6 {
        for j in 0..6 {
            let mut sum = 0.0;
            for (k, value) in values.iter().enumerate() {
                let rik: f64 = (0..6).map(|m| r.at(i, m) * g.at(m, k)).sum();
                let rjk: f64 = (0..6).map(|m| r.at(j, m) * g.at(m, k)).sum();
                sum += rik * value * rjk;
            }
            out.set(i, j, sum);
        }
    }
    out
}

/// A symmetric matrix with eigenvalues 3, −2, 1, 0, 5, −1 keeps exactly the part on 3, 1 and 5 (Higham 1988), to
/// 1e-12; one already positive semidefinite comes back unchanged; and a skew part is dropped whole.
#[test]
fn the_positive_part_keeps_the_positive_eigenvalues() {
    let mixed = built([3.0, -2.0, 1.0, 0.0, 5.0, -1.0]);
    let want = built([3.0, 0.0, 1.0, 0.0, 5.0, 0.0]);
    let got = mixed.positive_part(1.0);
    for i in 0..6 {
        for j in 0..6 {
            assert!(
                (got.at(i, j) - want.at(i, j)).abs() < 1e-12,
                "({i}, {j}): {} against {}",
                got.at(i, j),
                want.at(i, j)
            );
        }
    }
    let psd = built([3.0, 0.5, 1.0, 0.0, 5.0, 2.0]);
    let mut skewed = psd;
    skewed.set(0, 4, psd.at(0, 4) + 7.0);
    skewed.set(4, 0, psd.at(4, 0) - 7.0);
    let back = skewed.positive_part(1.0);
    for i in 0..6 {
        for j in 0..6 {
            assert!((back.at(i, j) - psd.at(i, j)).abs() < 1e-12, "({i}, {j})");
        }
    }
}

/// The split is the same whatever unit the length is in: a positive semidefinite matrix in `(v, ω)` is kept unchanged
/// at any length, and the projection of an indefinite one is positive semidefinite at any length.
#[test]
fn the_length_only_sets_the_units() {
    let psd = built([3.0, 0.5, 1.0, 0.0, 5.0, 2.0]);
    for length in [0.1, 1.0, 40.0] {
        let back = psd.positive_part(length);
        assert!((0..36).all(|k| (back.at(k / 6, k % 6) - psd.at(k / 6, k % 6)).abs() < 1e-11), "length {length}");
        let p = built([3.0, -2.0, 1.0, 0.0, 5.0, -1.0]).positive_part(length);
        for probe in [DVec3::new(1.0, -2.0, 0.5), DVec3::new(-0.3, 0.1, 2.0)] {
            let (f, m) = p.apply(probe, DVec3::new(probe.y, probe.z, probe.x));
            assert!(f.dot(probe) + m.dot(DVec3::new(probe.y, probe.z, probe.x)) >= -1e-12, "length {length}");
        }
    }
}
