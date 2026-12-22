//! A small deterministic random source (SplitMix64; Steele, Lea & Flood, "Fast splittable pseudorandom number
//! generators", OOPSLA 2014): the same seed gives the same scene and the same fuzz case on every machine.

/// SplitMix64.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Rng(u64);

impl Rng {
    /// A source seeded with `seed`.
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self(seed)
    }

    /// The next 64 random bits.
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// A number in `[0, 1)`.
    pub fn unit(&mut self) -> f64 {
        let x = self.next_u64();
        let hi = u32::try_from(x >> 32).unwrap_or(0);
        let lo = u32::try_from(x & 0xffff_ffff).unwrap_or(0);
        (f64::from(hi) + f64::from(lo) / 4_294_967_296.0) / 4_294_967_296.0
    }

    /// A number in `[lo, hi)`.
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }

    /// An index below `n` (0 when `n` is 0).
    pub fn below(&mut self, n: usize) -> usize {
        let n64 = u64::try_from(n).unwrap_or(u64::MAX);
        if n64 == 0 {
            return 0;
        }
        usize::try_from(self.next_u64() % n64).unwrap_or(0)
    }

    /// `true` with probability `p`.
    pub fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }

    /// A number spread evenly over the decades from `lo` to `hi` (both positive).
    pub fn log_range(&mut self, lo: f64, hi: f64) -> f64 {
        libm::exp(self.range(libm::log(lo), libm::log(hi)))
    }

    /// `first` or one of `others`, each as likely.
    pub fn one<T: Copy>(&mut self, first: T, others: &[T]) -> T {
        let k = self.below(others.len() + 1);
        k.checked_sub(1).and_then(|k| others.get(k)).copied().unwrap_or(first)
    }
}
