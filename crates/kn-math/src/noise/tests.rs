//! The counter noise's range, determinism and moments.

use super::{gaussian, uniform};

/// Uniform in (0, 1]; the same key the same bits and a different key other bits; a million Gaussians with mean 0 and
/// variance 1 within 0.5 % (their standard errors are 0.1 % and 0.14 %).
#[test]
fn the_counter_noise_is_uniform_and_gaussian() {
    let mut sum = 0.0;
    let mut squares = 0.0;
    for k in 0..1_000_000_u64 {
        let u = uniform(1, 2, k, 3);
        assert!(u > 0.0 && u <= 1.0);
        let g = gaussian(1, 2, k, 3);
        sum += g;
        squares += g * g;
    }
    let count = 1.0e6;
    assert!((sum / count).abs() < 5e-3 && (squares / count - 1.0).abs() < 5e-3, "{} {}", sum / count, squares / count);
    assert!(uniform(1, 2, 3, 4) == uniform(1, 2, 3, 4) && uniform(1, 2, 3, 4) != uniform(1, 2, 3, 5));
}
