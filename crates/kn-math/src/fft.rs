//! A deterministic fast Fourier transform: iterative radix-2 Cooley–Tukey (Cooley and Tukey, "An algorithm for the
//! machine calculation of complex Fourier series", Math. Comp. 19, 1965), decimation in time, in one fixed order of
//! operations, with each twiddle factor computed directly by `libm` rather than by recurrence, so the same input
//! gives the same bits on every machine and thread count.
//!
//! The forward transform is `X_k = Σ x_n e^(−2πi kn/N)`; the inverse is `x_n = (1/N) Σ X_k e^(+2πi kn/N)`. Grids of
//! two and three dimensions are stored with the first axis fastest and transformed one axis at a time, all the lines
//! along it together: the operations are each line's own, in the one order, whatever lies beside it.

use crate::Complex;

/// Transforms `data` in place, forward or inverse. Returns `false`, leaving `data` as it was, if its length is not
/// a power of two.
pub fn fft(data: &mut [Complex], inverse: bool) -> bool {
    fft_grid(data, &[data.len()], inverse)
}

/// The twiddle factors of every pass over lines of one length, worked out once however many lines there are.
struct Factors {
    /// The length.
    n: usize,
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
        Self { n, twiddles, inverse }
    }

    /// Transforms `width` lines at once, their real parts in `re` and their imaginary ones in `im`: the first element of
    /// each line side by side, then their second ones and so on. Every line goes through the same steps, so the processor
    /// takes several in one instruction.
    fn transform(&self, re: &mut [f64], im: &mut [f64], width: usize) {
        let n = self.n;
        if n < 2 {
            return;
        }
        let bits = n.trailing_zeros();
        for i in 0..n {
            let j = i.reverse_bits() >> (usize::BITS - bits);
            if j > i {
                swap(re, i * width, j * width, width);
                swap(im, i * width, j * width, width);
            }
        }
        for (re, im) in re.chunks_exact_mut(4 * width).zip(im.chunks_exact_mut(4 * width)) {
            quarters(re, im, width, self.inverse);
        }
        let first = if n < 4 { 1 } else { 4 };
        let (mut half, mut rest) = (first, self.twiddles.get(first - 1..).unwrap_or_default());
        while half < n {
            let (twiddles, after) = rest.split_at(half.min(rest.len()));
            for (re, im) in re.chunks_exact_mut(2 * half * width).zip(im.chunks_exact_mut(2 * half * width)) {
                let ((ar, br), (ai, bi)) = (re.split_at_mut(half * width), im.split_at_mut(half * width));
                let low = ar.chunks_exact_mut(width).zip(ai.chunks_exact_mut(width));
                let high = br.chunks_exact_mut(width).zip(bi.chunks_exact_mut(width));
                for (((ar, ai), (br, bi)), w) in low.zip(high).zip(twiddles) {
                    butterfly(ar, ai, br, bi, *w);
                }
            }
            (half, rest) = (2 * half, after);
        }
        if self.inverse {
            let scale = 1.0 / count(n);
            re.iter_mut().chain(im).for_each(|x| *x *= scale);
        }
    }
}

/// Swaps the `width` numbers from `i` on with those from `j` on, `j` later by `width` or more.
fn swap(x: &mut [f64], i: usize, j: usize, width: usize) {
    let (low, high) = x.split_at_mut(j);
    if let (Some(a), Some(b)) = (low.get_mut(i..i + width), high.get_mut(..width)) {
        a.swap_with_slice(b);
    }
}

/// The first two rounds as one, over four rows of `width`: their turns are by quarters, nothing to multiply.
fn quarters(re: &mut [f64], im: &mut [f64], width: usize, inverse: bool) {
    let ((ar, cr), (ai, ci)) = (re.split_at_mut(2 * width), im.split_at_mut(2 * width));
    let ((ar, br), (cr, dr)) = (ar.split_at_mut(width), cr.split_at_mut(width));
    let ((ai, bi), (ci, di)) = (ai.split_at_mut(width), ci.split_at_mut(width));
    sums(ar, br);
    sums(ai, bi);
    sums(cr, dr);
    sums(ci, di);
    sums(ar, cr);
    sums(ai, ci);
    if inverse {
        turned_sums(br, bi, dr, di);
    } else {
        turned_sums(bi, br, di, dr);
    }
}

// The four loops below stand apart, each number's row an argument of its own, for the compiler then knows that no two of
// them overlap, and only then takes several numbers at once.

/// `(a, b)` to `(a + w b, a − w b)`.
#[inline(never)]
fn butterfly(ar: &mut [f64], ai: &mut [f64], br: &mut [f64], bi: &mut [f64], w: Complex) {
    for (((ar, ai), br), bi) in ar.iter_mut().zip(ai).zip(br).zip(bi) {
        let (re, im) = (*br * w.re - *bi * w.im, *br * w.im + *bi * w.re);
        (*br, *bi) = (*ar - re, *ai - im);
        (*ar, *ai) = (*ar + re, *ai + im);
    }
}

/// `(a, b)` to `(a + b, a − b)`.
#[inline(never)]
fn sums(a: &mut [f64], b: &mut [f64]) {
    for (a, b) in a.iter_mut().zip(b) {
        (*a, *b) = (*a + *b, *a - *b);
    }
}

/// `(b, d)` to `(b + i d, b − i d)`; with real and imaginary parts the other way about, to `(b − i d, b + i d)`.
#[inline(never)]
fn turned_sums(br: &mut [f64], bi: &mut [f64], dr: &mut [f64], di: &mut [f64]) {
    for (((br, bi), dr), di) in br.iter_mut().zip(bi).zip(dr).zip(di) {
        let (re, im) = (*dr, *di);
        (*dr, *di) = (*br + im, *bi - re);
        (*br, *bi) = (*br - im, *bi + re);
    }
}

/// Puts the columns of `x`, a grid of rows of `len`, where its rows were, by way of `room`, as long as `x`.
fn turn_over(x: &mut Vec<f64>, room: &mut Vec<f64>, len: usize) {
    let high = x.len() / len;
    for (column, to) in room.chunks_exact_mut(high).enumerate() {
        for (to, row) in to.iter_mut().zip(x.chunks_exact(len)) {
            if let Some(x) = row.get(column) {
                *to = *x;
            }
        }
    }
    core::mem::swap(x, room);
}

/// Transforms a grid of `dims` (first axis fastest) in place along every axis. Returns `false`, leaving `data` as it
/// was, if any side is not a power of two or the sides do not multiply to its length.
pub fn fft_grid(data: &mut [Complex], dims: &[usize], inverse: bool) -> bool {
    let total = dims.iter().try_fold(1_usize, |acc, &d| acc.checked_mul(d));
    if total != Some(data.len()) || !dims.iter().all(|d| d.is_power_of_two()) {
        return false;
    }
    let Some((&first, others)) = dims.split_first() else { return true };
    let (mut re, mut im): (Vec<f64>, Vec<f64>) = data.iter().map(|c| (c.re, c.im)).unzip();
    let mut room = vec![0.0; data.len()];
    // The first axis' lines lie one after another: side by side, and back.
    let across = data.len() / first;
    [&mut re, &mut im].into_iter().for_each(|x| turn_over(x, &mut room, first));
    let mut factors = Factors::new(first, inverse);
    factors.transform(&mut re, &mut im, across);
    [&mut re, &mut im].into_iter().for_each(|x| turn_over(x, &mut room, across));
    let mut stride = first;
    for &len in others {
        if len != factors.n {
            factors = Factors::new(len, inverse);
        }
        let block = stride * len;
        for (re, im) in re.chunks_exact_mut(block).zip(im.chunks_exact_mut(block)) {
            factors.transform(re, im, stride);
        }
        stride = block;
    }
    for (c, (re, im)) in data.iter_mut().zip(re.into_iter().zip(im)) {
        *c = Complex::new(re, im);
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
