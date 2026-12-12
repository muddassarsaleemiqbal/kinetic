//! The dense factor's pivots.

use super::Factor;

/// The round 18 review, nit 3: a row whose share is NaN (its reference NaN) keeps its place when it is first, as the
/// search before spike `blocks` kept it: no NaN is passed and none replaces the row searched from. Started from −∞,
/// the search gave the first place to the next finite share.
#[test]
fn a_nan_share_keeps_its_row_in_place() {
    let m = [1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0];
    let f = Factor::new(&m, &[f64::NAN, 1.0, 1.0], 3).unwrap();
    assert_eq!(f.order.first(), Some(&0), "pivots in the order {:?}", f.order);
}
