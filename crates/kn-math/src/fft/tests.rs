//! The transform against the discrete Fourier transform's definition, summed directly, and its identities.

use super::{count, fft, fft_grid};
use crate::Complex;

fn signal(n: usize) -> Vec<Complex> {
    (0..n)
        .map(|i| {
            let x = count(i);
            Complex::new(libm::sin(0.3 * x) + 0.1 * x, libm::cos(1.7 * x) - 0.05 * x * x)
        })
        .collect()
}

/// The direct sum `Σ x_n e^(−2πi kn/N)`.
fn direct(x: &[Complex]) -> Vec<Complex> {
    let n = count(x.len());
    (0..x.len())
        .map(|k| {
            x.iter().enumerate().fold(Complex::ZERO, |acc, (j, v)| {
                acc + *v * Complex::polar(1.0, -2.0 * core::f64::consts::PI * count(k * j) / n)
            })
        })
        .collect()
}

/// For lengths 1 to 256 the transform matches the direct sum within 1e-11 of the signal's scale, the inverse brings
/// the signal back within 1e-13, and Parseval's `Σ|x|² = (1/N) Σ|X|²` holds within 1e-12; a length that is not a
/// power of two is refused untouched.
#[test]
fn the_transform_is_the_dft() {
    for n in [1, 2, 4, 8, 64, 256] {
        let x = signal(n);
        let mut y = x.clone();
        assert!(fft(&mut y, false));
        let scale = x.iter().map(|v| v.abs()).fold(1.0, f64::max) * count(n);
        for (a, b) in y.iter().zip(direct(&x)) {
            assert!((*a - b).abs() < 1e-11 * scale, "n = {n}: {a:?} against {b:?}");
        }
        let energy: f64 = x.iter().map(|v| v.norm_sqr()).sum();
        let spectral: f64 = y.iter().map(|v| v.norm_sqr()).sum::<f64>() / count(n);
        assert!((energy - spectral).abs() < 1e-12 * energy.max(1.0), "n = {n}");
        assert!(fft(&mut y, true));
        for (a, b) in y.iter().zip(&x) {
            assert!((*a - *b).abs() < 1e-13 * scale, "n = {n}");
        }
    }
    let mut odd = signal(12);
    assert!(!fft(&mut odd, false) && odd == signal(12));
}

/// A grid's transform is the separable sum: a single mode `e^(2πi (a x / 8 + b y / 4 + c z / 2))` on an 8 × 4 × 2 grid
/// goes to one bin of height 64 at `(a, b, c)`; sides that do not fit are refused.
#[test]
fn a_grid_transforms_along_every_axis() {
    let dims = [8, 4, 2];
    let (a, b, c) = (3, 1, 1);
    let mut grid: Vec<Complex> = (0..64)
        .map(|i| {
            let (x, y, z) = (i % 8, (i / 8) % 4, i / 32);
            let turns = count(a * x) / 8.0 + count(b * y) / 4.0 + count(c * z) / 2.0;
            Complex::polar(1.0, 2.0 * core::f64::consts::PI * turns)
        })
        .collect();
    let original = grid.clone();
    assert!(fft_grid(&mut grid, &dims, false));
    for (i, v) in grid.iter().enumerate() {
        let want = if i == a + 8 * (b + 4 * c) { 64.0 } else { 0.0 };
        assert!((v.re - want).abs() < 1e-12 && v.im.abs() < 1e-12, "bin {i}: {v:?}");
    }
    assert!(fft_grid(&mut grid, &dims, true));
    assert!(grid.iter().zip(&original).all(|(p, q)| (*p - *q).abs() < 1e-14));
    let before = grid.clone();
    assert!(!fft_grid(&mut grid, &[8, 8, 2], false) && grid == before);
}

/// A grid's lines go through together, and each comes out as it does alone, to the bit.
#[test]
fn a_line_among_others_is_the_line_alone() {
    let (wide, high) = (16, 32);
    for inverse in [false, true] {
        let mut grid = signal(wide * high);
        let mut want = grid.clone();
        assert!(fft_grid(&mut grid, &[wide, high], inverse));
        assert!(want.chunks_exact_mut(wide).all(|row| fft(row, inverse)));
        for column in 0..wide {
            let mut line: Vec<Complex> = want.iter().skip(column).step_by(wide).copied().collect();
            assert!(fft(&mut line, inverse));
            want.iter_mut().skip(column).step_by(wide).zip(line).for_each(|(to, from)| *to = from);
        }
        let bits = |x: &[Complex]| x.iter().map(|c| [c.re.to_bits(), c.im.to_bits()]).collect::<Vec<_>>();
        assert_eq!(bits(&grid), bits(&want));
    }
}
