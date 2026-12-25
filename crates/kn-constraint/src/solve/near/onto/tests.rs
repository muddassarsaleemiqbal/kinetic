//! The rows' solve on their coordinates against the elimination of their own matrix.

use super::{EMPTY, Gives, NONE, Onto, Square, eliminate};

/// What sixteen rows give one another, `rank` of them on their own and the others by those: as rows on few coordinates do.
fn gives(rank: usize) -> Vec<f64> {
    let mut noise = 0x9e37_79b9_u64;
    let mut next = || {
        noise = noise.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        f64::from(u32::try_from(noise >> 40).unwrap()) / 2.0_f64.powi(24) - 0.5
    };
    let half: Vec<f64> = (0..16 * rank).map(|k| next() * if k / rank % 6 < 3 { 30.0 } else { 1.0 }).collect();
    let of = |r: usize| &half[r * rank..(r + 1) * rank];
    (0..256).map(|k| of(k / 16).iter().zip(of(k % 16)).map(|(a, b)| a * b).sum()).collect()
}

#[test]
fn rows_solved_on_their_coordinates_move_as_by_their_own_matrix() {
    for (rank, slides) in [(16, 0), (16, 3), (9, 0), (9, 1), (4, 3)] {
        let w = gives(rank);
        let onto = Onto::plain(16, &w);
        for (a, b) in w.iter().zip(onto.full()) {
            assert!((a - b).abs() < 1e-11 * 30.0 * 30.0 * 16.0, "{a} against {b}, rank {rank}");
        }
        // Each row pushes back by so much of its velocity, and of a point that slides two by its normal's.
        let stiff = |r: usize| if r.is_multiple_of(3) { 1e6 } else { 40.0 };
        let mut own: Vec<Vec<f64>> = (0..16).map(|_| vec![0.0; 16]).collect();
        let mut k = Gives::default();
        onto.clear(&mut k);
        for (r, line) in own.iter_mut().enumerate().filter(|(r, _)| r.is_multiple_of(3) || r / 3 >= slides) {
            onto.outer(&mut k, (r, r), stiff(r));
            line[r] = stiff(r);
        }
        for point in 0..slides {
            let (n, by) = (3 * point, [0.4 * 1e6, -0.3 * 1e6]);
            onto.slide(&mut k, n, [(n + 1, by[0]), (n + 2, by[1])].into_iter());
            (own[n + 1][n], own[n + 2][n]) = (by[0], by[1]);
        }
        let mut f = vec![NONE; 3];
        let asked: Vec<f64> = (0..16).map(|r| f64::from(u32::try_from(r * 7 % 5).unwrap()) - 1.5).collect();
        asked.iter().enumerate().for_each(|(r, by)| onto.push(&mut f, r, *by));
        assert!(onto.solve(&mut k, &mut f));
        let mut v = vec![0.0; 16];
        onto.read_all(&mut v, &f);
        // `(1 + W K) v = W f`.
        let at = |a: usize, b: usize| w[16 * a + b];
        let mut whole = vec![NONE; 54];
        for r in 0..18 {
            for c in 0..18 {
                let sum: f64 = if r < 16 && c < 16 { (0..16).map(|m| at(r, m) * own[m][c]).sum() } else { 0.0 };
                whole[3 * r + c / 6][c % 6] = sum + if r == c { 1.0 } else { 0.0 };
            }
        }
        let mut rhs = vec![NONE; 3];
        for r in 0..16 {
            rhs[r / 6][r % 6] = (0..16).map(|m| at(r, m) * asked[m]).sum();
        }
        assert!(eliminate(&mut whole, &mut rhs));
        let most = asked.iter().enumerate().fold(0.0, |most: f64, (r, _)| most.max(at(r, r)));
        for (a, b) in v.iter().zip(rhs.as_flattened()) {
            assert!((a - b).abs() < 1e-7 * most, "{a} against {b}, rank {rank}, {slides} sliding");
        }
    }
}

#[test]
fn what_moves_as_one_is_one_coordinate() {
    // A deck on a slide: an impulse along x moves it, and none other does.
    let mut deck: Square = EMPTY;
    deck[3][3] = 0.02;
    let half = super::blocks::halved(&[deck], 1);
    assert!(half[0].iter().enumerate().all(|(r, row)| (r == 3) == (*row != NONE)));
}
