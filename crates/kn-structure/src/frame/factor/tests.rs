//! The front-by-front factor against the sparse LU, and the frames it must refuse.

use kn_math::{DMat3, DVec3};
use kn_sparse::{Lu, SolveError};

use super::{Entry, Factor};
use crate::frame::Blocks;

/// A symmetric 6 × 6 block, positive definite, different for each `seed`.
fn stiff(seed: usize) -> Blocks {
    let s = f64::from(u32::try_from(seed % 7).unwrap());
    let ff = DMat3::from_diagonal(DVec3::new(3.0 + s, 2.0, 5.0 - 0.5 * s));
    let fm = DMat3::from_cols(DVec3::new(0.1, 0.4, -0.2), DVec3::new(0.0, 0.1 * s, 0.3), DVec3::new(-0.3, 0.0, 0.2));
    let mm = DMat3::from_diagonal(DVec3::new(2.0, 4.0, 3.0 + s));
    [[ff, fm], [fm.transpose(), mm]]
}

fn times(b: &Blocks, by: f64) -> Blocks {
    b.map(|row| row.map(|m| m * by))
}

/// Springs between neighbours of an `across` × `along` × `up` lattice, and a weak one from each node to the ground.
fn lattice(across: usize, along: usize, up: usize) -> (Vec<DVec3>, Vec<Entry>) {
    let real = |i: usize| f64::from(u32::try_from(i).unwrap());
    let number = |x: usize, y: usize, z: usize| (z * along + y) * across + x;
    let (mut at, mut entries) = (Vec::new(), Vec::new());
    for z in 0..up {
        for y in 0..along {
            for x in 0..across {
                let i = number(x, y, z);
                at.push(DVec3::new(real(x), 0.9 * real(y), 1.3 * real(z)));
                entries.push(((i, i), times(&stiff(i), 0.01)));
                let next = [
                    (x + 1 < across, number(x + 1, y, z)),
                    (y + 1 < along, number(x, y + 1, z)),
                    (z + 1 < up, number(x, y, z + 1)),
                ];
                for j in next.into_iter().filter(|n| n.0).map(|n| n.1) {
                    let k = stiff(i + j);
                    entries.extend([((i, i), k), ((j, j), k)]);
                    // Given on either side of the diagonal.
                    entries.push(((if i % 2 == 0 { (i, j) } else { (j, i) }), times(&k, -1.0)));
                }
            }
        }
    }
    (at, entries)
}

fn entry(b: &Blocks, i: usize, j: usize) -> f64 {
    b[i / 3][j / 3].col(j % 3)[i % 3]
}

/// The same matrix's sparse LU.
fn reference(n: usize, entries: &[Entry]) -> Lu<f64> {
    let each = |f: &mut dyn FnMut(usize, usize, f64)| {
        for ((p, q), k) in entries {
            for i in 0..6 {
                for j in 0..6 {
                    f(6 * p + i, 6 * q + j, entry(k, i, j));
                    if p != q {
                        f(6 * q + j, 6 * p + i, entry(k, i, j));
                    }
                }
            }
        }
    };
    let mut pairs = Vec::new();
    each(&mut |i, j, _| pairs.push((i, j)));
    let mut lu = Lu::symbolic(6 * n, &pairs);
    each(&mut |i, j, v| assert!(lu.add(i, j, v)));
    lu.factor().unwrap();
    lu
}

fn sides(n: usize) -> Vec<[f64; 3]> {
    (0..6 * n).map(|i| [1.0, f64::from(u32::try_from(i % 11).unwrap()) - 5.0, if i == 7 { 1.0 } else { 0.0 }]).collect()
}

#[test]
fn it_answers_as_a_sparse_lu_does() {
    for size in [(1, 1, 1), (2, 1, 1), (17, 4, 1), (5, 23, 1), (4, 5, 6), (40, 1, 1)] {
        let (at, entries) = lattice(size.0, size.1, size.2);
        let factor = Factor::new(&at, &entries).unwrap();
        let (mut b, mut y) = (sides(at.len()), Vec::new());
        factor.solve_block(&mut b, &mut y);
        let (mut c, mut y) = (sides(at.len()), Vec::new());
        reference(at.len(), &entries).solve_block(&mut c, &mut y);
        for (b, c) in b.iter().flatten().zip(c.iter().flatten()) {
            assert!((b - c).abs() <= 1e-9 * (1.0 + c.abs()), "{size:?}: {b} for {c}");
        }
    }
}

/// A frame large enough for its sides to have threads of their own is the same each time.
#[test]
fn it_is_the_same_bits_each_time() {
    let (at, entries) = lattice(60, 24, 1);
    let solved = || {
        let (mut b, mut y) = (sides(at.len()), Vec::new());
        Factor::new(&at, &entries).unwrap().solve_block(&mut b, &mut y);
        b
    };
    let first = solved();
    assert!((0..5).all(|_| solved() == first));
}

#[test]
fn parts_that_nothing_joins_are_solved_each_alone() {
    let (mut at, mut entries) = lattice(6, 3, 1);
    let n = at.len();
    let (more, others) = lattice(4, 4, 1);
    at.extend(more.iter().map(|&p| p + DVec3::X * 2.5));
    entries.extend(others.iter().map(|&((p, q), k)| ((p + n, q + n), k)));
    let (mut b, mut y) = (sides(at.len()), Vec::new());
    Factor::new(&at, &entries).unwrap().solve_block(&mut b, &mut y);
    let mut c = sides(at.len());
    reference(at.len(), &entries).solve_block(&mut c, &mut y);
    for (b, c) in b.iter().flatten().zip(c.iter().flatten()) {
        assert!((b - c).abs() <= 1e-9 * (1.0 + c.abs()), "{b} for {c}");
    }
}

#[test]
fn a_part_nothing_holds_is_singular() {
    let loose = Factor::new(&[DVec3::ZERO, DVec3::X], &[((0, 0), stiff(1))]).map(|_| ());
    assert_eq!(loose, Err(SolveError::Singular));
}
