//! A ten-inch booster against sums by hand.

use kn_units::{Meters, Newtons, Pascals, Seconds};

use super::{Booster, BoosterSpec};

const OPEN: f64 = 101_325.0;
const DT: f64 = 1.0 / 240.0;

/// Holds `foot` N on it for `seconds` with `manifold` Pa at its hose and a master cylinder of 4.45 cm² whose brakes take 8 cm³ for 100
/// bar; the last push's total and air's share, N.
fn push(b: &mut Booster, foot: f64, manifold: f64, seconds: f64) -> [f64; 2] {
    let (mut last, mut moved) = ([0.0; 2], 0.0);
    let mut t = 0.0;
    while t < seconds {
        let p = (Pascals::new(manifold), Pascals::new(OPEN));
        let out = b.step(Newtons::new(foot), p, Meters::new(moved), Seconds::new(DT));
        last = [out.total.value(), out.air.value()];
        let bar = last[0] / 4.45e-4 / 1e5;
        moved += (0.08e-6 * bar / 4.45e-4 - moved) * 0.5;
        t += DT;
    }
    last
}

/// At a manifold of 0.35 bar the ten-inch diaphragm, 431 cm² of it working, has 0.64 bar over it to give, 2.77 kN. So 600 N on the rod
/// make 600 + 4 × 560 = 2,840 N, and 1,200 N only 1,200 + 2,770, the runout past 730 N. Let go, it gives nothing.
#[test]
fn it_multiplies_the_foot_until_its_vacuum_is_all_used() {
    let mut b = Booster::new(BoosterSpec::single(10.0), Pascals::new(OPEN));
    let fresh = push(&mut b, 600.0, OPEN, 1.0);
    assert!((fresh[0] - 600.0).abs() < 1.0, "never yet sucked empty: {fresh:?}");
    push(&mut b, 0.0, 3.5e4, 5.0);
    assert!((b.pressures()[0].value() - 3.7e4).abs() < 500.0, "{:?}", b.pressures());
    let light = push(&mut b, 600.0, 3.5e4, 1.0);
    assert!((light[0] - 2_840.0).abs() < 30.0, "{light:?}");
    let hard = push(&mut b, 1_200.0, 3.5e4, 1.0);
    assert!((hard[1] - 2_770.0).abs() < 60.0, "{hard:?}");
    push(&mut b, 0.0, 3.5e4, 1.0);
    assert!(push(&mut b, 0.0, 3.5e4, 0.1)[1] < 10.0);
}

/// The engine off, its check valve keeps what it has for an hour, as nothing leaks. The first push of 700 N moves the rod 12.4 mm by hand
/// (69 bar), so 535 of its front's 2,698 cm³ are swept and 0.37 bar there become 0.46: 0.55 bar over 431 cm² help with 2,380 N.
/// Each after it is helped less, and the fourth hardly.
#[test]
fn with_the_engine_off_it_helps_a_few_pushes_and_goes_hard() {
    let mut b = Booster::new(BoosterSpec::single(10.0), Pascals::new(OPEN));
    push(&mut b, 0.0, 3.5e4, 5.0);
    push(&mut b, 0.0, OPEN, 3_600.0);
    let helps: Vec<f64> = (0..5)
        .map(|_| {
            let [_, air] = push(&mut b, 700.0, OPEN, 1.0);
            push(&mut b, 0.0, OPEN, 1.0);
            air
        })
        .collect();
    assert!((helps[0] - 2_380.0).abs() < 60.0, "{helps:?}");
    assert!(helps.windows(2).all(|w| w[1] < w[0]), "{helps:?}");
    assert!(helps[1] > 0.4 * helps[0] && helps[3] < 0.25 * helps[0], "{helps:?}");
}
