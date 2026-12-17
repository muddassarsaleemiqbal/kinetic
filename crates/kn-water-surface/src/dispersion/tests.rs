//! HYDW-02's dispersion half (Dean and Dalrymple 1991 §3.4; DNV-RP-C205 §3.2.2), against hand values.

use kn_units::{Meters, RadiansPerMeter, RadiansPerSecond};

use super::{GRAVITY, frequency, group_speed, wavenumber};

fn close(got: f64, want: f64, rel: f64) -> bool {
    ((got - want) / want).abs() <= rel
}

/// An 8 s wave: in deep water `L₀ = g T² / 2π` = 99.890 m; in 8 m of water its wavenumber is 0.096 828 7 rad/m
/// (64.890 m, solved by hand to round-off), its phase speed `√((g/k) tanh kh)` = 8.111 21 m/s within 0.1 % and its
/// group speed `(c/2)(1 + 2kh / sinh 2kh)` = 6.850 88 m/s; very long waves go at `√(g h)`, short ones at `√(g/k)`.
#[test]
fn hydw_02_linear_dispersion_at_any_depth() {
    let pi = core::f64::consts::PI;
    let omega = RadiansPerSecond::new(2.0 * pi / 8.0);
    let deep = wavenumber(omega, None).value();
    assert!(close(2.0 * pi / deep, GRAVITY * 64.0 / (2.0 * pi), 1e-12) && close(2.0 * pi / deep, 99.889_72, 1e-6));
    let h = Some(Meters::new(8.0));
    let k = wavenumber(omega, h).value();
    assert!(close(k, 0.096_828_699, 1e-8), "{k}");
    let c = frequency(RadiansPerMeter::new(k), h).value() / k;
    assert!(close(c, kn_math::det::sqrt(GRAVITY / k * kn_math::det::tanh(8.0 * k)), 1e-3), "{c}");
    assert!(close(c, 8.111_21, 1e-5), "{c}");
    assert!(close(group_speed(RadiansPerMeter::new(k), h).value(), 6.850_88, 1e-5));
    let long = 1e-4;
    let shallow = frequency(RadiansPerMeter::new(long), h).value() / long;
    assert!(close(shallow, kn_math::det::sqrt(GRAVITY * 8.0), 1e-6), "{shallow}");
    let short = 2.0;
    let fast = frequency(RadiansPerMeter::new(short), h).value() / short;
    assert!(close(fast, kn_math::det::sqrt(GRAVITY / short), 1e-12), "{fast}");
    for w in [0.05, 0.4, 1.0, 3.0, 10.0] {
        let k = wavenumber(RadiansPerSecond::new(w), h);
        assert!(close(frequency(k, h).value(), w, 1e-12), "{w}");
    }
}
