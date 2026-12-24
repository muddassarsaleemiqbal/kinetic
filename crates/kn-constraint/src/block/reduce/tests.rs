use super::super::kept::Kept;
use super::super::{REGULARISE, Terms, active_set};
use super::Reduced;
use crate::rows::{Kind, NO_FAST, Owner, Row, Side, Slid};

fn row(kind: Kind) -> Row {
    Row {
        sides: [Side::Still; 3],
        kind,
        owner: Owner::Coupling(0),
        c: 0.0,
        mass: 0.0,
        share: 1.0,
        fast: NO_FAST,
        lambda: 0.0,
        held: 0.0,
    }
}

/// What a block solves: on its reduction where one is built, else the whole block's active set (`block.rs`).
fn solved(rows: &[Row], a: &[f64], free: &[f64], terms: &[Terms]) -> Vec<f64> {
    let n = rows.len();
    let members: Vec<usize> = (0..n).collect();
    let base: Vec<f64> = terms.iter().map(|t| t.r).collect();
    let start = vec![0.0; n];
    match Reduced::new(rows, &members, a, free) {
        Some(r) => r.solve(a, &base, (terms, free), (&start, &mut Kept::default())),
        None => whole(a, free, terms),
    }
}

/// The whole block's active set, its matrix regularised as `solve_blocks` regularises it.
fn whole(a: &[f64], free: &[f64], terms: &[Terms]) -> Vec<f64> {
    let n = terms.len();
    let mut m = a.to_vec();
    for i in 0..n {
        if let Some(slot) = m.get_mut(i * n + i) {
            *slot += a[i * n + i].abs() * REGULARISE;
        }
    }
    let base: Vec<f64> = terms.iter().map(|t| t.r).collect();
    active_set(&m, &base, (terms, free), (&vec![0.0; n], &mut Kept::default()), n)
}

/// The round 15 review's finding 6: two unit-inertia shafts with dry friction (each row on its own shaft) geared 1:1
/// by a coupling, the first turning at 1 rad/s, the second at rest. The friction rows and the coupling are dependent
/// (the coupling is the difference of the two), so the block's answer is its least-norm one, (−2/3, −1/3, −1/3) N·m·s
/// with the friction inside its ±2 bound: eliminating the coupling first and taking the least answer of the friction
/// rows alone gave (−1/2, −1/2) and a coupling impulse of −1/2, a mesh torque 50 % high. What the block solves must be
/// the whole block's answer, with the friction free and with it at its bound.
#[test]
fn a_reduced_block_with_dependent_rows_across_its_parts_gives_the_whole_blocks_answer() {
    let a = [1.0, 0.0, 1.0, 0.0, 1.0, -1.0, 1.0, -1.0, 2.0];
    let free = [1.0, 1.0, 2.0];
    for max in [2.0, 0.25] {
        let rows = [
            row(Kind::Bounded { max, slid: Slid::No }),
            row(Kind::Bounded { max, slid: Slid::No }),
            row(Kind::Equality),
        ];
        let terms = [
            Terms { r: 1.0, lo: -max, hi: max, soft: 0.0 },
            Terms { r: 0.0, lo: -max, hi: max, soft: 0.0 },
            Terms { r: 1.0, lo: f64::NEG_INFINITY, hi: f64::INFINITY, soft: 0.0 },
        ];
        let (got, want) = (solved(&rows, &a, &free, &terms), whole(&a, &free, &terms));
        for (g, w) in got.iter().zip(&want) {
            assert!((g - w).abs() < 1e-6, "max {max}: the block solved {got:?}, the whole block {want:?}");
        }
        if max > 1.0 {
            for (w, e) in want.iter().zip([-2.0 / 3.0, -1.0 / 3.0, -1.0 / 3.0]) {
                assert!((w - e).abs() < 1e-6, "the whole block's answer {want:?}");
            }
        }
    }
}

/// Rows dependent among the block's other rows alone keep its reduction: the first shaft's stop and its dry friction,
/// both along its one freedom, with the coupling to the second shaft. Their null direction has nothing on the
/// coupling, so the least answer on the Schur complement is the block's; the reduction is built and agrees with the
/// whole block, the stop free and pushing.
#[test]
fn a_reduced_block_with_rows_dependent_among_its_others_keeps_its_reduction() {
    let a = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 2.0];
    let free = [1.0, 1.0, 2.0];
    let rows = [row(Kind::Bounded { max: 0.25, slid: Slid::No }), row(Kind::Limit), row(Kind::Equality)];
    assert!(Reduced::new(&rows, &[0, 1, 2], &a, &free).is_some(), "no reduction");
    for (speed, gap) in [(-1.0, 0.0), (1.0, 0.0)] {
        let terms = [
            Terms { r: speed, lo: -0.25, hi: 0.25, soft: 0.0 },
            Terms { r: speed + gap, lo: 0.0, hi: f64::INFINITY, soft: 0.0 },
            Terms { r: speed, lo: f64::NEG_INFINITY, hi: f64::INFINITY, soft: 0.0 },
        ];
        let (got, want) = (solved(&rows, &a, &free, &terms), whole(&a, &free, &terms));
        for (g, w) in got.iter().zip(&want) {
            assert!((g - w).abs() < 1e-6, "speed {speed}: the block solved {got:?}, the whole block {want:?}");
        }
    }
}
