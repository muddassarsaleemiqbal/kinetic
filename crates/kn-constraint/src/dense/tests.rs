//! The dense factor's pivots.

use super::{Factor, solve_symmetric};

/// The round 18 review, nit 3: a row whose share is NaN (its reference NaN) keeps its place when it is first, as the
/// search before spike `blocks` kept it: no NaN is passed and none replaces the row searched from. Started from −∞,
/// the search gave the first place to the next finite share.
#[test]
fn a_nan_share_keeps_its_row_in_place() {
    let m = [1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0];
    let f = Factor::new(&m, &[f64::NAN, 1.0, 1.0], 3).unwrap();
    assert_eq!(f.order.first(), Some(&0), "pivots in the order {:?}", f.order);
}

/// A row beside one that next to nothing holds, 1e11 on its diagonal, is solved all the same (decisions §773).
#[test]
fn a_faint_row_does_not_hide_the_others() {
    // Two rows of a 20 kg body's own, 0.05 of it free, one with a compliance of 0.03, and one held by next to nothing.
    let (free, soft) = ([0.05, 0.05, 0.05], [0.0, 0.03, 1e11]);
    let a = [[0.05, 0.02, 0.01], [0.02, 0.05, 0.02], [0.01, 0.02, 0.05]];
    let mut m: Vec<f64> = (0..9).map(|k| a[k / 3][k % 3] + if k % 4 == 0 { soft[k / 3] } else { 0.0 }).collect();
    let whole = m.clone();
    let rhs = [1.0, -2.0, 0.5];
    let mut x = rhs;
    assert!(solve_symmetric(&mut m, &mut x, &free, 3));
    for (row, b) in whole.chunks(3).zip(rhs) {
        let left: f64 = row.iter().zip(x).map(|(a, x)| a * x).sum::<f64>() - b;
        assert!(left.abs() < 1e-9, "{x:?}: {left}");
    }
}
