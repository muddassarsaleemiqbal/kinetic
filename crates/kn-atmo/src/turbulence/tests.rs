//! The scales (MIL-F-8785C §3.7.2.3) against hand values.

use kn_units::{Meters, MetersPerSecond};

use super::scales;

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
