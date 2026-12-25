//! The rows' solve on their coordinates against the elimination of their own matrix.

use kn_body::Sv;
use kn_math::DVec3;

use super::{EMPTY, Gives, NONE, Onto, Six, Square, eliminate};
use crate::rows::{Kind, NO_FAST, Owner, Row, Side};

/// Numbers from −0.5 to 0.5.
fn noise() -> impl FnMut() -> f64 {
    let mut noise = 0x9e37_79b9_u64;
    move || {
        noise = noise.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        f64::from(u32::try_from(noise >> 40).unwrap()) / 2.0_f64.powi(24) - 0.5
    }
}

/// What sixteen rows give one another, `rank` of them on their own and the others by those: as rows on few coordinates do.
fn gives(rank: usize) -> Vec<f64> {
    let mut next = noise();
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
    let half = super::blocks::halved(vec![deck], 1);
    assert!(half[0].iter().enumerate().all(|(r, row)| (r == 3) == (*row != NONE)));
}

/// Contacts on two bodies of one tree and one of another, some between two of them either way round, and two stops of the first tree beside
/// them: each moves the others by what its bodies' answers say, and a row goes no further than its own tree's coordinates.
#[test]
fn rows_between_bodies_move_each_other_as_the_bodies_do() {
    let mut next = noise();
    // The coordinates of bodies (5, 1), (5, 3) and (7, 0) and then the stops': what a tree's give another's is nothing.
    let of_tree = |c: usize| if (12..18).contains(&c) { 7 } else { 5 };
    let half: Vec<Vec<f64>> =
        (0..20).map(|r| (0..20).map(|c| if of_tree(r) == of_tree(c) { next() } else { 0.0 }).collect()).collect();
    let w = |a: usize, b: usize| half[a].iter().zip(&half[b]).map(|(a, b)| a * b).sum::<f64>();
    let mut squares = vec![EMPTY; 16];
    for (a, b) in (0..20).flat_map(|a| (0..20).map(move |b| (a, b))) {
        squares[a / 6 * 4 + b / 6][a % 6][b % 6] = w(a, b);
    }
    let on = [(5, 1), (5, 3), (7, 0)];
    let mut along: Vec<Vec<f64>> = Vec::new();
    let mut rows = Vec::new();
    for bodies in [vec![0], vec![1], vec![2], vec![1, 2], vec![2, 0], vec![1, 0], vec![2]] {
        let (mut sides, mut c) = ([Side::Still; 3], vec![0.0; 20]);
        for (side, &body) in sides.iter_mut().zip(&bodies) {
            let j: Six = core::array::from_fn(|_| next());
            c[6 * body..6 * body + 6].copy_from_slice(&j);
            let j = Sv::new(DVec3::from_slice(&j[..3]), DVec3::from_slice(&j[3..]));
            *side = Side::Body { tree: on[body].0, link: on[body].1, j, body };
        }
        along.push(c);
        rows.push(Row {
            sides,
            kind: Kind::Limit,
            owner: Owner::Contact { point: 0, axis: 0 },
            c: 0.0,
            mass: 0.0,
            share: 1.0,
            fast: NO_FAST,
            lambda: 0.0,
            held: 0.0,
        });
    }
    along.extend((18..20).map(|k| (0..20).map(|c| f64::from(u8::from(c == k))).collect()));
    let onto = Onto::new(&rows, &on, 2, squares);
    let full = onto.full();
    let moves = |a: &[f64], b: &[f64]| (0..400).map(|k| a[k / 20] * w(k / 20, k % 20) * b[k % 20]).sum::<f64>();
    for (k, got) in full.iter().enumerate() {
        let asked = moves(&along[k / 9], &along[k % 9]);
        assert!((got - asked).abs() < 1e-12, "rows {} and {}: {got}, {asked}", k / 9, k % 9);
    }
    assert_eq!((onto.row(0).0, onto.row(2).0, onto.row(2).1.len(), onto.row(3).0), (0, 2, 1, 0));
}
