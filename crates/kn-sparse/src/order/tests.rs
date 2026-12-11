use super::minimum_degree;

/// A path 0–1–2–3: the ends have degree 1, so 0 goes first (the lowest index of the least degree), then 1 (now
/// an end), then 2 and 3. No fill.
#[test]
fn a_path_is_eliminated_from_its_lowest_end() {
    assert_eq!(minimum_degree(4, &[(0, 1), (1, 2), (2, 3)]), [0, 1, 2, 3]);
}

/// A star, 0 at the centre of 1 to 4: the leaves go first, lowest index first, until the centre's degree falls to 1
/// and ties with the last leaf, when the centre's lower index wins.
#[test]
fn a_stars_leaves_go_before_its_centre() {
    assert_eq!(minimum_degree(5, &[(0, 1), (0, 2), (0, 3), (0, 4)]), [1, 2, 3, 0, 4]);
}

/// AMD orders every unknown of a 60 × 60 grid exactly once, and its factorisation fills no more than the exact
/// minimum degree's (whose ties broken by the lowest index fill a grid worse; the crate audit measured a fifth fewer
/// multiply-subtracts on a 100 × 100 mesh).
#[test]
fn amd_orders_a_grid_with_no_more_fill_than_minimum_degree() {
    let side = 60;
    let n = side * side;
    let mut pairs = Vec::new();
    for r in 0..side {
        for c in 0..side {
            let i = r * side + c;
            if c + 1 < side {
                pairs.push((i, i + 1));
            }
            if r + 1 < side {
                pairs.push((i, i + side));
            }
        }
    }
    let amd = crate::approximate_minimum_degree(n, &pairs).unwrap();
    let mut seen = vec![false; n];
    for &i in &amd {
        assert!(!seen[i], "{i} ordered twice");
        seen[i] = true;
    }
    let stored = |order: Vec<usize>| crate::Lu::<f64>::ordered(order, &pairs).stored();
    let (by_amd, by_degree) = (stored(amd), stored(super::minimum_degree(n, &pairs)));
    assert!(by_amd <= by_degree, "AMD stores {by_amd} entries, minimum degree {by_degree}");
}
