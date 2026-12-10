use super::{Bounds, box_qp};

const OPEN: Bounds = Bounds { lo: f64::NEG_INFINITY, hi: f64::INFINITY };
const PUSH: Bounds = Bounds { lo: 0.0, hi: f64::INFINITY };

fn close(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
}

/// Unbounded, it is `M x = −b`: `[[2, 1], [1, 2]] x = [3, 3]` gives `x = [1, 1]`.
#[test]
fn unbounded_it_solves_the_linear_system() {
    let x = box_qp(&[2.0, 1.0, 1.0, 2.0], &[-3.0, -3.0], &[OPEN, OPEN], &[0.0, 0.0], 2);
    assert!(close(&x, &[1.0, 1.0]), "{x:?}");
}

/// `b = [1, −3]`, both pushing: unbounded it would be `[−5/3, 7/3]`, so the first rests at zero and the second
/// takes `3/2`, where the first's `w = 3/2 + 1 = 5/2` pushes outward as a lower bound's must.
#[test]
fn a_row_that_would_pull_rests_at_its_bound() {
    for start in [[0.0, 0.0], [5.0, 0.0], [0.0, 9.0]] {
        let x = box_qp(&[2.0, 1.0, 1.0, 2.0], &[1.0, -3.0], &[PUSH, PUSH], &start, 2);
        assert!(close(&x, &[0.0, 1.5]), "from {start:?}: {x:?}");
    }
}

/// `x − 5` with `x ≤ 2`: it stops at 2.
#[test]
fn an_upper_bound_holds() {
    let x = box_qp(&[1.0], &[-5.0], &[Bounds { lo: -2.0, hi: 2.0 }], &[0.0], 1);
    assert!(close(&x, &[2.0]), "{x:?}");
}

/// For generated positive definite programs (`M = L Lᵀ + 0.05 I`, mixed bounds, from anywhere), the answer meets the
/// optimality conditions: within its bounds, `w = 0` inside them, `w ≥ 0` at a lower bound, `w ≤ 0` at an upper.
#[test]
fn generated_programs_meet_the_optimality_conditions() {
    let mut seed: u64 = 0x2545_F491_4F6C_DD1D;
    let mut next = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        f64::from(u32::try_from(seed >> 40).unwrap_or(0)) / f64::from(1u32 << 24) * 2.0 - 1.0
    };
    for n in [1usize, 2, 5, 12, 30] {
        for _ in 0..20 {
            let l: Vec<f64> = (0..n * n).map(|_| next()).collect();
            let mut m = vec![0.0; n * n];
            for i in 0..n {
                for j in 0..n {
                    let s: f64 = (0..n).map(|k| l[i * n + k] * l[j * n + k]).sum();
                    m[i * n + j] = s + if i == j { 0.05 } else { 0.0 };
                }
            }
            let b: Vec<f64> = (0..n).map(|_| next()).collect();
            let bounds: Vec<Bounds> = (0..n)
                .map(|i| match i % 3 {
                    0 => PUSH,
                    1 => Bounds { lo: -0.3, hi: 0.3 },
                    _ => OPEN,
                })
                .collect();
            let start: Vec<f64> = (0..n).map(|_| next()).collect();
            let x = box_qp(&m, &b, &bounds, &start, n);
            for i in 0..n {
                let w: f64 = b[i] + (0..n).map(|k| m[i * n + k] * x[k]).sum::<f64>();
                let t = bounds[i];
                assert!(x[i] >= t.lo && x[i] <= t.hi, "n {n} row {i}: {} outside", x[i]);
                let tol = 1e-7;
                if x[i] > t.lo && x[i] < t.hi {
                    assert!(w.abs() < tol, "n {n} row {i}: inside with w {w}");
                } else if x[i] == t.lo && t.lo < t.hi {
                    assert!(w > -tol, "n {n} row {i}: at its lower bound with w {w}");
                } else if x[i] == t.hi && t.lo < t.hi {
                    assert!(w < tol, "n {n} row {i}: at its upper bound with w {w}");
                }
            }
        }
    }
}

/// Two identical rows (two contacts on one point) pushing to stop a closing speed of 1 with `M = [[1, 1], [1, 1]]`:
/// any split of an impulse of 1 does it, and the least one is shared, `[½, ½]`.
#[test]
fn dependent_rows_share_the_impulse() {
    let x = box_qp(&[1.0, 1.0, 1.0, 1.0], &[-1.0, -1.0], &[PUSH, PUSH], &[0.0, 0.0], 2);
    assert!(close(&x, &[0.5, 0.5]), "{x:?}");
}
