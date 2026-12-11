use super::*;

/// The tridiagonal matrix [[a, 1, 0], [1, 3, 1], [0, 1, 2]], stamped.
fn stamp(lu: &mut Lu<f64>, a: f64) {
    lu.clear();
    for (r, c, v) in [(0, 0, a), (0, 1, 1.0), (1, 0, 1.0), (1, 1, 3.0), (1, 2, 1.0), (2, 1, 1.0), (2, 2, 2.0)] {
        assert!(lu.add(r, c, v));
    }
}

fn pattern() -> Lu<f64> {
    Lu::symbolic(3, &[(0, 1), (1, 0), (1, 2), (2, 1)])
}

fn solved(lu: &mut Lu<f64>) -> Vec<f64> {
    lu.factor().unwrap();
    let mut b = vec![1.0, 2.0, 3.0];
    lu.solve(&mut b);
    b
}

fn close(x: &[f64], want: &[f64]) {
    for (a, b) in x.iter().zip(want) {
        assert!((a - b).abs() < 1e-14, "{x:?} against {want:?}");
    }
}

#[test]
fn a_tridiagonal_system_solves_to_its_hand_values() {
    // 4x + y = 1, x + 3y + z = 2, y + 2z = 3: y = 1/9, x = 2/9, z = 13/9.
    let mut lu = pattern();
    stamp(&mut lu, 4.0);
    close(&solved(&mut lu), &[2.0 / 9.0, 1.0 / 9.0, 13.0 / 9.0]);
}

#[test]
fn a_changed_matrix_is_factorised_again() {
    // With 5x + y = 1: y = 3/23, x = 4/23, z = 33/23.
    let mut lu = pattern();
    stamp(&mut lu, 4.0);
    solved(&mut lu);
    stamp(&mut lu, 5.0);
    close(&solved(&mut lu), &[4.0 / 23.0, 3.0 / 23.0, 33.0 / 23.0]);
}

#[test]
fn the_same_matrix_stamped_again_keeps_its_factorisation_and_its_bits() {
    let mut fresh = pattern();
    stamp(&mut fresh, 4.0);
    let once = solved(&mut fresh);
    let mut reused = pattern();
    stamp(&mut reused, 7.0);
    solved(&mut reused);
    stamp(&mut reused, 4.0);
    solved(&mut reused);
    stamp(&mut reused, 4.0);
    assert_eq!(solved(&mut reused), once);
}

#[test]
fn a_singular_matrix_is_reported_and_not_kept() {
    let mut lu = pattern();
    lu.clear();
    assert_eq!(lu.factor(), Err(SolveError::Singular));
    stamp(&mut lu, 4.0);
    close(&solved(&mut lu), &[2.0 / 9.0, 1.0 / 9.0, 13.0 / 9.0]);
}

#[test]
fn a_solve_at_a_few_unknowns_matches_the_whole_solve_there() {
    // A ladder of 40 unknowns, each joined to the next and to the one ten on, diagonally dominant.
    let n = 40;
    let mut pairs = Vec::new();
    for i in 0..n {
        for j in [i + 1, i + 10] {
            if j < n {
                pairs.push((i, j));
                pairs.push((j, i));
            }
        }
    }
    let mut lu = Lu::symbolic(n, &pairs);
    for i in 0..n {
        assert!(lu.add(i, i, 5.0 + f64::from(u32::try_from(i % 7).unwrap())));
    }
    for &(i, j) in &pairs {
        assert!(lu.add(i, j, -1.0 - 0.01 * f64::from(u32::try_from(i + j).unwrap())));
    }
    lu.factor().unwrap();
    let (mut y, mut rows) = (Vec::new(), Vec::new());
    for at in [vec![(3, 1.0)], vec![(0, 2.0), (17, -1.0)], vec![(39, 0.5), (12, 1.5), (25, -3.0)]] {
        let mut whole = vec![0.0; n];
        for &(i, v) in &at {
            whole[i] = v;
        }
        lu.solve(&mut whole);
        let mut few = at.clone();
        lu.solve_at(&mut few, &mut y, &mut rows);
        for &(i, v) in &few {
            assert!((v - whole[i]).abs() <= 1e-15 * whole[i].abs().max(1.0), "{i}: {v} against {}", whole[i]);
        }
        assert!(y.iter().all(|&v| v == 0.0), "the scratch is left zero");
    }
}

#[test]
fn several_sides_solved_at_once_match_one_solve_each_bit_for_bit() {
    let n = 30;
    let mut pairs = Vec::new();
    for i in 0..n {
        for j in [i + 1, i + 7] {
            if j < n {
                pairs.push((i, j));
                pairs.push((j, i));
            }
        }
    }
    let mut lu = Lu::symbolic(n, &pairs);
    for i in 0..n {
        assert!(lu.add(i, i, 4.0 + f64::from(u32::try_from(i % 5).unwrap())));
    }
    for &(i, j) in &pairs {
        assert!(lu.add(i, j, -0.5 - 0.03 * f64::from(u32::try_from(i * j % 11).unwrap())));
    }
    lu.factor().unwrap();
    let side = |j: usize, i: usize| f64::from(u32::try_from(i * (j + 2) % 13).unwrap()) - 6.0;
    let mut many: Vec<[f64; 3]> = (0..n).map(|i| [0, 1, 2].map(|j| side(j, i))).collect();
    lu.solve_block(&mut many, &mut Vec::new());
    for j in 0..3 {
        let mut one: Vec<f64> = (0..n).map(|i| side(j, i)).collect();
        lu.solve(&mut one);
        for (i, (&x, sides)) in one.iter().zip(&many).enumerate() {
            assert_eq!(x.to_bits(), sides[j].to_bits(), "side {j}, unknown {i}");
        }
    }
}

#[test]
fn a_stamped_matrix_multiplies_to_its_hand_values() {
    // [[4, 1, 0], [1, 3, 1], [0, 1, 2]] (1, 2, 3) = (6, 10, 8); the values survive a factorisation.
    let mut lu = pattern();
    stamp(&mut lu, 4.0);
    lu.factor().unwrap();
    let values = lu.values().to_vec();
    let mut y = vec![0.0; 3];
    lu.multiply(&values, &[1.0, 2.0, 3.0], &mut y);
    close(&y, &[6.0, 10.0, 8.0]);
    lu.clear();
    lu.set_values(&values);
    assert_eq!(lu.values(), values.as_slice());
}

/// A ring 0–1–2–3–0 eliminated in order: taking out 0 joins its neighbours 1 and 3, the one fill-in (Gaussian
/// elimination by hand), so the factors hold the 4 diagonals, the 8 entries off it and the fill both ways: 14.
#[test]
fn a_rings_factors_hold_its_one_fill_in() {
    let ring = [(0, 1), (1, 2), (2, 3), (3, 0)];
    let pairs: Vec<(usize, usize)> = ring.iter().flat_map(|&(a, b)| [(a, a), (a, b), (b, a)]).collect();
    let lu = Lu::<f64>::ordered(vec![0, 1, 2, 3], &pairs);
    assert_eq!(lu.stored(), 14);
    assert!(lu.slot(1, 3).is_some() && lu.slot(3, 1).is_some());
    // Eliminated 1 first instead, its neighbours 0 and 2 join instead.
    let other = Lu::<f64>::ordered(vec![1, 0, 2, 3], &pairs);
    assert!(other.slot(0, 2).is_some() && other.slot(1, 3).is_none());
}

/// A solve after a factorisation that failed gives zero, never the last good factorisation's pivots against the
/// failed one's matrix (the determinism and safety audit, R2: the inverse pivots were kept, the factors cleared).
#[test]
fn a_solve_after_a_failed_factorisation_gives_zero() {
    let mut lu = pattern();
    stamp(&mut lu, 4.0);
    close(&solved(&mut lu), &[2.0 / 9.0, 1.0 / 9.0, 13.0 / 9.0]);
    // A first pivot of zero.
    stamp(&mut lu, 0.0);
    assert_eq!(lu.factor(), Err(SolveError::Singular));
    assert!(!lu.is_factored());
    let mut b = vec![1.0, 2.0, 3.0];
    lu.solve(&mut b);
    assert_eq!(b, [0.0; 3]);
    let (mut at, mut y, mut rows) = (vec![(2, 1.0)], Vec::new(), Vec::new());
    lu.solve_at(&mut at, &mut y, &mut rows);
    assert_eq!(at, [(2, 0.0)]);
    stamp(&mut lu, 4.0);
    close(&solved(&mut lu), &[2.0 / 9.0, 1.0 / 9.0, 13.0 / 9.0]);
}
