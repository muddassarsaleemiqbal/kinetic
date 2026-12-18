//! WTH-16b: a strike 3403 m away in 15 °C air, a = √(1.4 × 287.05287 × 288.15) = 340.294 m/s, so the thunder starts
//! 3403 / 340.294 = 10.000 s later (ISO 2533; ±1 ms).

use kn_units::{Kelvin, Meters};

use super::{sound_speed, thunder_delay};

#[test]
fn wth_16b_thunder_delay() {
    let air = Kelvin::new(288.15).unwrap();
    assert!((sound_speed(air).value() - 340.294).abs() < 1e-3);
    assert!((thunder_delay(Meters::new(3403.0), air).value() - 10.0).abs() < 1e-3);
}
