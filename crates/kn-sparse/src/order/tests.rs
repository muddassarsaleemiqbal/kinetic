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
