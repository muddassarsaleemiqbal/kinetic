//! A deterministic fast Fourier transform: iterative radix-2 Cooley–Tukey (Cooley and Tukey, "An algorithm for the
//! machine calculation of complex Fourier series", Math. Comp. 19, 1965), decimation in time, in one fixed order of
//! operations, with each twiddle factor computed directly by `libm` rather than by recurrence, so the same input
//! gives the same bits on every machine and thread count.
//!
//! The forward transform is `X_k = Σ x_n e^(−2πi kn/N)`; the inverse is `x_n = (1/N) Σ X_k e^(+2πi kn/N)`. Grids of
//! two and three dimensions are stored with the first axis fastest and transformed one axis at a time.

use crate::Complex;

/// Transforms `data` in place, forward or inverse. Returns `false`, leaving `data` as it was, if its length is not
/// a power of two.
pub fn fft(data: &mut [Complex], inverse: bool) -> bool {
    let n = data.len();
    if !n.is_power_of_two() {
        return false;
    }
    let bits = n.trailing_zeros();
    if bits == 0 {
        return true;
    }
    for i in 0..n {
        let j = i.reverse_bits() >> (usize::BITS - bits);
        if j > i {
            data.swap(i, j);
        }
    }
    let sign = if inverse { 1.0 } else { -1.0 };
    let mut half = 1;
    while half < n {
        let span = 2.0 * count(half);
        let twiddles: Vec<Complex> =
            (0..half).map(|j| Complex::polar(1.0, sign * 2.0 * core::f64::consts::PI * count(j) / span)).collect();
        for chunk in data.chunks_exact_mut(2 * half) {
            let (low, high) = chunk.split_at_mut(half);
            for ((a, b), w) in low.iter_mut().zip(high.iter_mut()).zip(&twiddles) {
                let t = *b * *w;
                *b = *a - t;
                *a += t;
            }
        }
        half *= 2;
    }
    if inverse {
        let scale = 1.0 / count(n);
        for x in data.iter_mut() {
            *x = x.scale(scale);
        }
    }
    true
}

/// Transforms a grid of `dims` (first axis fastest) in place along every axis. Returns `false`, leaving `data` as it
/// was, if any side is not a power of two or the sides do not multiply to its length.
pub fn fft_grid(data: &mut [Complex], dims: &[usize], inverse: bool) -> bool {
    let total = dims.iter().try_fold(1_usize, |acc, &d| acc.checked_mul(d));
    if total != Some(data.len()) || !dims.iter().all(|d| d.is_power_of_two()) {
        return false;
    }
    let mut stride = 1;
    let mut line = Vec::new();
    for &len in dims {
        let block = stride * len;
        for start in (0..data.len()).filter(|i| i % block < stride) {
            line.clear();
            line.extend(data.iter().skip(start).step_by(stride).take(len).copied());
            fft(&mut line, inverse);
            for (x, y) in data.iter_mut().skip(start).step_by(stride).take(len).zip(&line) {
                *x = *y;
            }
        }
        stride = block;
    }
    true
}

/// `n` as a float, exactly for any count below 2⁵³.
fn count(n: usize) -> f64 {
    let n = u64::try_from(n).unwrap_or(u64::MAX);
    let high = f64::from(u32::try_from(n >> 32).unwrap_or(u32::MAX));
    let low = f64::from(u32::try_from(n & 0xFFFF_FFFF).unwrap_or(0));
    high * 4_294_967_296.0 + low
}

#[cfg(test)]
mod tests;
