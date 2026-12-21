//! IEC 61008-1's operating band and Table 1's times.

use kn_units::Amps;

use super::{Delay, Residual};

const RATED: Amps = Amps::new(0.030);

fn at(law: &Residual, multiple: f64) -> Option<f64> {
    law.time(Amps::new(multiple * RATED.value())).map(|t| t.value())
}

/// Neither type operates at 0.5 `IΔn`; both operate at `IΔn`.
#[test]
fn half_the_rated_residual_holds_and_the_rated_residual_operates() {
    for law in [Residual::general(RATED), Residual::selective(RATED)] {
        assert_eq!(at(&law, 0.5), None, "{:?} at 0.5 IΔn", law.delay);
        assert!(at(&law, 1.0).is_some(), "{:?} at IΔn", law.delay);
    }
}

/// General type: within 0.3 s at `IΔn`, 0.15 s at 2 `IΔn`, 0.04 s at 5 `IΔn` and at 5 A (Table 1). Type S: within
/// 0.5, 0.2, 0.15 and 0.15 s, and not before 0.13, 0.06, 0.05 and 0.04 s.
#[test]
fn break_times_are_inside_table_1() {
    let general = Residual::general(RATED);
    let selective = Residual::selective(RATED);
    assert_eq!(selective.delay, Delay::Selective);
    let five_amps = 5.0 / RATED.value();
    for (m, most, s_most, s_least) in
        [(1.0, 0.3, 0.5, 0.13), (2.0, 0.15, 0.2, 0.06), (5.0, 0.04, 0.15, 0.05), (five_amps, 0.04, 0.15, 0.04)]
    {
        let g = at(&general, m).unwrap();
        assert!(g <= most, "general at {m} IΔn: {g} s");
        let s = at(&selective, m).unwrap();
        assert!((s_least..=s_most).contains(&s), "type S at {m} IΔn: {s} s");
    }
}
