//! The jet against its laws by hand, and its books.

use core::f64::consts::PI;

use crate::exhaust::{Emissions, Mouth, Outside};

/// 80 mm at 30 m/s, 600 K, into 300 K: `(ρ_0 / ρ_a)^½` is 0.707, so half a metre out its axis has 6.2 × 0.707 × 0.16 = 0.70
/// of its speed and 5 × 0.707 × 0.16 = 0.57 of its heat. The mean flow carries across any plane 4 × 6.2 × 5.0 × 0.0067 = 0.83 of
/// the heat that left the mouth, a little less where it is still warm, and the jet's eddies the rest. A panel there gathers by hand 0.55 × 0.7 × 0.0037 × 21 m/s × (170 /
/// 470) × its soot.
#[test]
fn a_jet_thins_as_measured_ones_do_and_blackens_a_cold_panel() {
    let air = Outside { pressure: 101_325.0, temperature: 300.0, humidity: 0.5 };
    let mouth = Mouth { bore: 0.08, silencer: 0.01, loss: 12.0, skin: 0.0 };
    let density = 101_325.0 / (287.0 * 600.0);
    let flow = 30.0 * density * mouth.area();
    let gas = Emissions { flow, temperature: 600.0, black: 5e-5 * flow, ..Emissions::default() };
    let plume = mouth.plume(&gas, &mouth.breathe(&gas, 50.0, &air), &air);
    let near = plume.at(0.5, 0.0);
    assert!((near.speed - 21.0).abs() < 0.1 && (near.temperature - 469.7).abs() < 0.5, "{near:?}");
    assert!((plume.at(0.1, 0.0).speed - 30.0).abs() < 1e-9, "in its core");
    let far = 3.0;
    let carried: f64 = (0..2_000)
        .map(|k| {
            let r = 1e-3 * (f64::from(k) + 0.5);
            let w = plume.at(far, r);
            w.speed * 101_325.0 / (287.0 * w.temperature) * (w.temperature - 300.0) * 2.0 * PI * r * 1e-3
        })
        .sum();
    assert!((0.75..0.85).contains(&(carried / (flow * 300.0))), "{}", carried / (flow * 300.0));
    let lays = near.blackens(300.0);
    let hand = 0.55 * 0.7 * 0.0037 * 21.0 * (169.7 / 469.7) * near.soot;
    assert!((lays / hand - 1.0).abs() < 0.01 && lays > 0.0, "{lays} {hand}");
    assert!(near.blackens(500.0) == 0.0 && plume.at(0.5, 0.3).blackens(300.0) < 1e-3 * lays);
}
