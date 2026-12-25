//! The rows' solve on their coordinates, with the matrix's inverse and without.

use super::{NONE, Onto, Six, inverted};

/// A symmetric positive matrix of twelve coordinates, some a thousand times as easily moved as others.
fn gives() -> Vec<Six> {
    let mut noise = 0x9e37_79b9_u64;
    let mut next = || {
        noise = noise.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        f64::from(u32::try_from(noise >> 40).unwrap()) / 2.0_f64.powi(24) - 0.5
    };
    let half: Vec<f64> = (0..144).map(|k| next() * if k / 12 % 6 < 3 { 30.0 } else { 1.0 }).collect();
    let mut out = vec![NONE; 24];
    for (r, c) in (0..144).map(|k| (k / 12, k % 12)) {
        let sum: f64 = (0..12).map(|k| half[12 * r + k] * half[12 * c + k]).sum();
        out[2 * r + c / 6][c % 6] = sum + if r == c { 0.1 } else { 0.0 };
    }
    out
}

#[test]
fn its_inverse_gives_what_elimination_does() {
    let w = gives();
    let inverse = inverted(&w, 2).unwrap();
    let mut plain = Onto { sixes: 2, w, ..Onto::default() };
    for symmetric in [true, false] {
        let mut k = vec![NONE; 24];
        for r in 0..12 {
            for c in 0..12 {
                let both = f64::from(u32::try_from((r * c) % 5 + (r + c) % 3).unwrap());
                k[2 * r + c / 6][c % 6] = if r == c { 4e3 } else { both * 7.0 };
            }
        }
        if !symmetric {
            k[3][1] += 90.0;
        }
        let f: Vec<Six> = vec![[1.0, -3.0, 0.4, 20.0, 300.0, -8.0], [0.0, 2.0, -0.7, 60.0, -50.0, 9.0]];
        let mut solved = [Vec::new(), Vec::new()];
        for (u, inverse) in solved.iter_mut().zip([None, Some(inverse.clone())]) {
            plain.inverse = inverse;
            assert!(plain.solve((&mut k.clone(), symmetric), &mut f.clone(), (&mut Vec::new(), u)));
        }
        let [by_elimination, by_inverse] = solved;
        for (a, b) in by_elimination.as_flattened().iter().zip(by_inverse.as_flattened()) {
            assert!((a - b).abs() < 1e-11, "{a} against {b}");
        }
    }
    // Coordinates that move as one have none.
    let mut w = gives();
    for c in 0..2 {
        w[2 + c] = w[c];
    }
    for r in 0..12 {
        w[2 * r][1] = w[2 * r][0];
    }
    assert!(inverted(&w, 2).is_none());
}
