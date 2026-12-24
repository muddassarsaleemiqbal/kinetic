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
    Factors::new(n, inverse).transform(data);
    true
}

/// The twiddle factors of every pass over lines of one length, worked out once however many lines there are.
struct Factors {
    /// Of the passes in turn, one after another: 1, 2, 4 … of them.
    twiddles: Vec<Complex>,
    inverse: bool,
}

impl Factors {
    /// For lines of `n`, a power of two.
    fn new(n: usize, inverse: bool) -> Self {
        let sign = if inverse { 1.0 } else { -1.0 };
        let mut twiddles = Vec::with_capacity(n);
        let mut half = 1;
        while half < n {
            let span = 2.0 * count(half);
            let angle = |j: usize| sign * 2.0 * core::f64::consts::PI * count(j) / span;
            twiddles.extend((0..half).map(|j| Complex::polar(1.0, angle(j))));
            half *= 2;
        }
        Self { twiddles, inverse }
    }

    /// Transforms `data`, of the length they are for.
    fn transform(&self, data: &mut [Complex]) {
        let n = data.len();
        let bits = n.trailing_zeros();
        if bits == 0 {
            return;
        }
        for i in 0..n {
            let j = i.reverse_bits() >> (usize::BITS - bits);
            if j > i {
                data.swap(i, j);
            }
        }
        // The first two rounds as one, whose turns are by quarters: nothing to multiply.
        for [a, b, c, d] in data.as_chunks_mut::<4>().0 {
            let (sum, less, other, gone) = (*a + *b, *a - *b, *c + *d, *c - *d);
            let turned = if self.inverse { Complex::new(-gone.im, gone.re) } else { Complex::new(gone.im, -gone.re) };
            (*a, *b, *c, *d) = (sum + other, less + turned, sum - other, less - turned);
        }
        let first = if n < 4 { 1 } else { 4 };
        let (mut half, mut rest) = (first, self.twiddles.get(first - 1..).unwrap_or_default());
        while half < n {
            let (twiddles, after) = rest.split_at(half.min(rest.len()));
            for chunk in data.chunks_exact_mut(2 * half) {
                let (low, high) = chunk.split_at_mut(half);
                for ((a, b), w) in low.iter_mut().zip(high.iter_mut()).zip(twiddles) {
                    let t = *b * *w;
                    *b = *a - t;
                    *a += t;
                }
            }
            (half, rest) = (2 * half, after);
        }
        if self.inverse {
            let scale = 1.0 / count(n);
            for x in data.iter_mut() {
                *x = x.scale(scale);
            }
        }
    }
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
    let mut factors: Option<(usize, Factors)> = None;
    for &len in dims {
        let block = stride * len;
        let (_, factors) = match factors.take() {
            Some(last) if last.0 == len => factors.insert(last),
            _ => factors.insert((len, Factors::new(len, inverse))),
        };
        for start in (0..data.len()).filter(|i| i % block < stride) {
            line.clear();
            line.extend(data.iter().skip(start).step_by(stride).take(len).copied());
            factors.transform(&mut line);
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
