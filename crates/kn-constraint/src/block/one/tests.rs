//! The scalar path gives the dense path's answer to the bit.

use super::super::{Terms, active_set};
use super::active_set_one;

/// A deterministic generator (a 64-bit linear congruential one, Knuth's MMIX constants), uniform in [−1, 1).
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        let top = u32::try_from(self.0 >> 32).unwrap_or(0);
        f64::from(top) / 2_147_483_648.0 - 1.0
    }
}

/// Every kind of row's bounds (an equality, a stop, dry friction, a frozen row), matrices from rounding to large and
/// below the dependence test, starts inside, at and past the bounds, and a matrix not finite: the scalar path's
/// impulse has the dense path's bits.
#[test]
fn one_row_matches_the_dense_active_set_to_the_bit() {
    let mut rng = Rng(19);
    let mut cases = 0;
    for _ in 0..20_000 {
        let scale = 10f64.powf(6.0 * rng.next());
        let m = match cases % 7 {
            0 => 1e-300,
            1 => f64::NAN,
            _ => scale * (1.0 + rng.next()),
        };
        let alone = m.abs() * if cases % 5 == 0 { 1e7 } else { 1.0 + rng.next().abs() };
        let max = 3.0 * rng.next().abs();
        let (lo, hi) = match cases % 4 {
            0 => (f64::NEG_INFINITY, f64::INFINITY),
            1 => (0.0, f64::INFINITY),
            2 => (-max, max),
            _ => (0.0, 0.0),
        };
        let t = Terms { r: 5.0 * rng.next(), lo, hi, soft: 0.0 };
        let base = 4.0 * rng.next() * scale;
        let start = match cases % 3 {
            0 => 2.0 * rng.next(),
            1 => hi.min(4.0),
            _ => lo.max(-4.0),
        };
        let dense = active_set(&[m], &[base], (&[t], &[alone]), &[start], 1);
        let scalar = active_set_one(m, base, t, alone, start);
        let first = dense.first().copied().unwrap_or(f64::NAN);
        assert!(
            first.to_bits() == scalar.to_bits() || (first.is_nan() && scalar.is_nan()),
            "m {m}, base {base}, terms {t:?}, alone {alone}, start {start}: dense {first}, scalar {scalar}"
        );
        cases += 1;
    }
}
