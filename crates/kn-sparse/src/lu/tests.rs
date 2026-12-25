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
        assert_eq!(y.len(), rows.len(), "a value for each row on the paths and no others");
    }
}

/// Two hundred feeders of three unknowns on one busbar: a solve on a feeder reads its own three rows and the busbar's, a few of the
/// hundreds of factors in that, and gives what the whole solve gives there.
#[test]
fn a_solve_on_one_of_many_feeders_reads_that_one_and_the_busbar() {
    let feeders = 200;
    let mut pairs = Vec::new();
    for f in 0..feeders {
        for (i, j) in [(0, 3 * f + 1), (3 * f + 1, 3 * f + 2), (3 * f + 2, 3 * f + 3)] {
            pairs.extend([(i, j), (j, i)]);
        }
    }
    let n = 3 * feeders + 1;
    let mut lu = Lu::symbolic(n, &pairs);
    for i in 0..n {
        assert!(lu.add(i, i, if i == 0 { 900.0 } else { 3.0 + 0.1 * f64::from(u32::try_from(i % 9).unwrap()) }));
    }
    for &(i, j) in &pairs {
        assert!(lu.add(i, j, -1.0 - 0.001 * f64::from(u32::try_from((i + 2 * j) % 13).unwrap())));
    }
    lu.factor().unwrap();
    let (mut y, mut rows) = (Vec::new(), Vec::new());
    for at in [vec![(3, 1.0)], vec![(450, 2.0), (451, 1.0)], vec![(0, 1.0)]] {
        let mut whole = vec![0.0; n];
        at.iter().for_each(|&(i, v)| whole[i] = v);
        lu.solve(&mut whole);
        let mut few = at;
        lu.solve_at(&mut few, &mut y, &mut rows);
        assert!(few.iter().all(|&(i, v)| (v - whole[i]).abs() <= 1e-15 * whole[i].abs()), "{few:?}");
        assert!(rows.len() <= 10, "{} rows for a feeder or two of two hundred", rows.len());
    }
}

/// The inverse between a few unknowns, eight columns at a time over their paths, is each unit's own solve bit for bit, and zero once a factorisation failed.
#[test]
fn an_inverse_between_a_few_is_each_units_solve_bit_for_bit() {
    let n = 60;
    let mut pairs = Vec::new();
    for i in 0..n {
        for j in [i + 1, i + 9, (i * i + 3) % n] {
            if j < n && j != i {
                pairs.push((i, j));
                pairs.push((j, i));
            }
        }
    }
    let mut lu = Lu::symbolic(n, &pairs);
    for i in 0..n {
        assert!(lu.add(i, i, 9.0 + f64::from(u32::try_from(i % 5).unwrap())));
    }
    for &(i, j) in &pairs {
        assert!(lu.add(i, j, -0.7 - 0.013 * f64::from(u32::try_from((3 * i + j) % 11).unwrap())));
    }
    lu.factor().unwrap();
    let (mut y, mut rows, mut out) = (Vec::new(), Vec::new(), Vec::new());
    for at in [vec![5], vec![0, 17, 59, 3], (0..20).map(|k| (7 * k + 2) % n).collect::<Vec<_>>()] {
        lu.inverse_at(&at, &mut out);
        for (c, &unit) in at.iter().enumerate() {
            let mut b: Vec<(usize, f64)> = at.iter().map(|&i| (i, if i == unit { 1.0 } else { 0.0 })).collect();
            lu.solve_at(&mut b, &mut y, &mut rows);
            for (r, (i, v)) in b.iter().enumerate() {
                assert_eq!(out[r * at.len() + c].to_bits(), v.to_bits(), "{i} from {unit}");
            }
        }
    }
    lu.clear();
    assert!(lu.factor().is_err());
    lu.inverse_at(&[1, 2], &mut out);
    assert!(out.iter().all(|&v| v == 0.0));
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

/// The recorded elimination (`program`) gives the same factors and pivots bit for bit as the gathering one, on random
/// patterns (a ring, chords and a dense corner, as networks have) and random values, unsymmetric as a valve's are.
#[test]
fn the_recorded_elimination_gives_the_same_factors_bit_for_bit() {
    let mut seed: u64 = 0x2545_f491_4f6c_dd1d;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    for n in [3_usize, 17, 60, 211] {
        let mut pairs = Vec::new();
        for i in 0..n {
            pairs.push((i, (i + 1) % n));
            pairs.push(((i + 1) % n, i));
            let j = usize::try_from(next() % u64::try_from(n).unwrap()).unwrap();
            pairs.push((i, j));
            pairs.push((j, i));
        }
        for i in 0..n.min(6) {
            for j in 0..n.min(6) {
                pairs.push((i, j));
            }
        }
        let mut a: Lu<f64> = Lu::symbolic(n, &pairs);
        let mut b = a.clone();
        b.recorded = program::Recorded::No;
        for _ in 0..3 {
            for lu in [&mut a, &mut b] {
                lu.clear();
            }
            for &(r, c) in &pairs {
                let v = f64::from(u32::try_from(next() % 1000).unwrap()) / 100.0 - 5.0;
                a.add(r, c, v);
                b.add(r, c, v);
            }
            for i in 0..n {
                a.add(i, i, 40.0);
                b.add(i, i, 40.0);
            }
            assert_eq!(a.factor(), b.factor());
            assert!(matches!(a.recorded, program::Recorded::Yes(_)), "not recorded at {n}");
            let bits = |x: &[f64]| x.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
            assert_eq!(bits(&a.factors), bits(&b.factors), "factors at {n}");
            assert_eq!(bits(&a.inverse), bits(&b.inverse), "pivots at {n}");
        }
    }
}

/// Sixty streets of a hundred nodes each on a ring of substations: its solves go by branches, and after a few entries are
/// rewritten the factors are those of the whole matrix factorised afresh. Both to the bit.
#[test]
fn a_matrix_changed_in_a_few_rows_and_solved_by_branches_is_the_same_bit_for_bit() {
    let (streets, long) = (60_usize, 100_usize);
    let n = streets * (long + 1);
    let f = |x: usize| f64::from(u32::try_from(x).unwrap());
    let mut pairs = Vec::new();
    let mut join = |a: usize, b: usize| pairs.extend([(a, b), (b, a), (a, a), (b, b)]);
    for s in 0..streets {
        join(s, (s + 1) % streets);
        for k in 0..long {
            let at = streets + s * long + k;
            join(at, if k == 0 { s } else { at - 1 });
            if k % 9 == 8 {
                join(at, at - 5);
            }
        }
    }
    let mut lu = Lu::<f64>::symbolic(n, &pairs);
    for &(a, b) in &pairs {
        lu.add(a, b, if a == b { 1.1 + 0.01 * f(a % 17) } else { -1.0 / f(3 + (a * b) % 7) });
    }
    lu.factor().unwrap();
    assert!(lu.branches.as_ref().unwrap().several());
    for round in 0..3 {
        lu.revise();
        for a in [round * 1000 + 70, round + 3, 5000 + round * 7] {
            lu.rewrite(lu.slot(a, a).unwrap(), 5.0 + f(a % 3));
        }
        lu.factor().unwrap();
        let done = lu.partial.again.iter().filter(|&&r| r).count();
        assert!((3..n / 4).contains(&done), "{done} of {n} rows done again");
        let mut whole = Lu::<f64>::symbolic(n, &pairs);
        whole.set_values(lu.values());
        whole.factor().unwrap();
        let bits = |x: &[f64]| x.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&lu.factors), bits(&whole.factors));
        assert_eq!(bits(&lu.inverse), bits(&whole.inverse));
        whole.branches = None;
        let mut x: Vec<f64> = (0..n).map(|i| f(i * 31 % 101) - 50.0).collect();
        let mut y = x.clone();
        lu.solve(&mut x);
        whole.solve(&mut y);
        assert_eq!(bits(&x), bits(&y));
    }
}

/// A lattice, a star about its last unknown and a chain that touches neither, no entry the same as the one across from it.
#[test]
fn units_squares_found_together_are_the_whole_solves() {
    let (grid, star, chain) = (24, 9, 5);
    let n = grid + star + chain;
    let mut one_way = Vec::new();
    for i in 0..grid {
        if i % 4 != 3 {
            one_way.push((i, i + 1));
        }
        if i + 4 < grid {
            one_way.push((i, i + 4));
        }
    }
    one_way.extend((grid..grid + star - 1).map(|i| (i, grid + star - 1)));
    one_way.push((3, grid + star - 1));
    one_way.extend((grid + star..n - 1).map(|i| (i, i + 1)));
    let pairs: Vec<(usize, usize)> = one_way.iter().flat_map(|&(i, j)| [(i, j), (j, i)]).collect();
    let real = |k: usize| f64::from(u32::try_from(k).unwrap());
    let mut lu = Lu::symbolic(n, &pairs);
    for i in 0..n {
        assert!(lu.add(i, i, 5.0 + real(i % 7)));
    }
    for &(i, j) in &pairs {
        assert!(lu.add(i, j, real((3 * i + 5 * j) % 11) * 0.17 - 1.1));
    }
    let weights: Vec<f64> = (0..n).map(|i| if i % 3 == 0 { 0.0 } else { 0.5 + real(i * i % 13) }).collect();
    let at: Vec<usize> = (0..n).rev().collect();
    let (mut work, mut found) = (Squares::default(), Vec::new());
    lu.squares_at(&weights, &at, &mut work, &mut found);
    assert!(found.len() == n && found.iter().all(|&f| f == (0.0, 0.0)), "not factorised yet");
    lu.factor().unwrap();
    // The second time with the scratch of the first.
    for _ in 0..2 {
        lu.squares_at(&weights, &at, &mut work, &mut found);
        for (&i, &(raised, sum)) in at.iter().zip(&found) {
            let mut x = vec![0.0; n];
            x[i] = 1.0;
            lu.solve(&mut x);
            let want: f64 = x.iter().zip(&weights).map(|(x, w)| w * x * x).sum();
            assert!((raised - x[i]).abs() <= 1e-15 * x[i].abs(), "{i}: {raised} for {}", x[i]);
            assert!((sum - want).abs() <= 1e-13 * want.max(x[i] * x[i]), "{i}: {sum} for {want}");
        }
    }
}
