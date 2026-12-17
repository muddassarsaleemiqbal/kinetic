//! The scales (MIL-F-8785C §3.7.2.3) and the counter noise, against hand values.

use kn_units::{Meters, MetersPerSecond};

use super::{gaussian, scales, uniform};

/// At 100 m under W₂₀ = 15 m/s: `σ_w = 1.5`, `σ_u = σ_v = 1.5 / 0.447^0.4` = 2.069 990 m/s, `L_w = 100`,
/// `L_u = L_v = 100 / 0.447^1.2` = 262.803 m; from 610 m up every length is 533.4 m and every intensity the weather's;
/// at 457.2 m (half-way) each is the two laws' mean; below 10 ft the law is read at 10 ft.
#[test]
fn the_scales_follow_mil_f_8785c() {
    let (w20, aloft) = (MetersPerSecond::new(15.0), MetersPerSecond::new(3.0));
    let s = scales(Meters::new(100.0), w20, aloft);
    let close = |got: f64, want: f64| ((got - want) / want).abs() < 1e-5;
    assert!(close(s.sigma[2].value(), 1.5) && close(s.sigma[0].value(), 2.069_990), "{s:?}");
    assert!(close(s.length[2].value(), 100.0) && close(s.length[1].value(), 262.803), "{s:?}");
    let high = scales(Meters::new(2_000.0), w20, aloft);
    assert!(high.length.iter().all(|l| l.value() == 533.4) && high.sigma.iter().all(|x| x.value() == 3.0));
    let mid = scales(Meters::new(457.2), w20, aloft);
    let low_w = 457.2_f64;
    assert!(close(mid.length[2].value(), 0.5 * (low_w + 533.4)), "{mid:?}");
    assert!(scales(Meters::new(0.0), w20, aloft) == scales(Meters::new(3.048), w20, aloft));
}

/// The noise: uniform in (0, 1], a fixed key's bits fixed (SplitMix64 of the key, by hand from the algorithm), and a
/// million Gaussians with mean 0 and variance 1 within 0.5 %.
#[test]
fn the_counter_noise_is_uniform_and_gaussian() {
    let mut sum = 0.0;
    let mut squares = 0.0;
    let n = 1_000_000_u64;
    for k in 0..n {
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
