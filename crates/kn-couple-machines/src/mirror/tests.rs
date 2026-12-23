//! A truck's mirror in the wind and on a shaken cab.

use super::*;

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// The blur, mrad, after four seconds at `kmh` on a cab shaken by `shaken` at `rate`.
fn blurs(mut mirror: Mirror, kmh: f64, (shaken, rate): (f64, f64)) -> f64 {
    for n in 0..960 {
        let now = f64::from(n) * DT.value();
        let foot = MetersPerSecondSquared::new(shaken * libm::sin(TAU * rate * now));
        mirror.step(MetersPerSecond::new(kmh / 3.6), foot, DT);
    }
    1e3 * mirror.blur().value()
}

/// Its arm by hand: `k = 3EI/L³` halved by its clamps, 27 Hz with 3.5 kg on it. The wind of 90 km/h holds it 0.35 mm back, as `F/k` has it.
#[test]
fn its_arm_is_a_cantilever() {
    let mut mirror = Mirror::truck();
    let second = PI / 64.0 * (0.028_f64.powi(4) - 0.024_f64.powi(4));
    let k = 0.5 * 3.0 * 205e9 * second / 0.35_f64.powi(3);
    let [back, twist] = mirror.rings().map(Hertz::value);
    println!("{back:.1} Hz back, {twist:.1} Hz round");
    assert!((back - libm::sqrt(k / 3.5) / TAU).abs() < 1e-9 && (20.0..35.0).contains(&back) && twist > back);
    let mut mean = 0.0;
    let wind = MetersPerSecond::new(25.0);
    for n in 0..4_800 {
        mirror.step(wind, MetersPerSecondSquared::new(0.0), DT);
        if n >= 2_400 {
            mean += mirror.back().value() / 2_400.0;
        }
    }
    let still = mirror.drag(wind).value() / k;
    println!("{mean} m back, by hand {still}");
    assert!((mean / still - 1.0).abs() < 0.02);
}

/// It blurs worst where the eddies shed at its own rate, near 65 km/h, ten times past what an eye can tell, and is five times clearer at 40 and at
/// 80, short of where they twist its tube. With its clamps loose it does so at 45.
#[test]
fn it_blurs_at_one_speed() {
    let worst = |mirror: Mirror| {
        let all: Vec<(f64, f64)> =
            (15..=60).map(|k| f64::from(k) * 2.0).map(|v| (v, blurs(mirror, v, (0.0, 1.0)))).collect();
        for (v, b) in all.iter().step_by(5) {
            println!("{v} km/h: {b:.2} mrad");
        }
        all.into_iter().fold((0.0, 0.0), |m, n| if n.1 > m.1 { n } else { m })
    };
    let (at, most) = worst(Mirror::truck());
    let own = Mirror::truck().rings()[0].value() * 0.2 / 0.3 * 3.6;
    println!("worst at {at} km/h, {most:.2} mrad; its own rate is shed at {own:.1}");
    assert!((at / own - 1.0).abs() < 0.05 && most > 3.0);
    for v in [40.0, 80.0] {
        assert!(blurs(Mirror::truck(), v, (0.0, 1.0)) < 0.2 * most);
    }
    let (loose, _) = worst(Mirror { tight: 0.5, ..Mirror::truck() });
    assert!((loose / at - 0.707).abs() < 0.05, "{loose}");
}

/// A cab shaken at a tenth of a metre a second squared does as little as that at 10 Hz, and twenty-five times as much at the head's own rate:
/// `1 / 2ζ`.
#[test]
fn a_shaken_cab_shakes_it() {
    let own = Mirror::truck().rings()[0].value();
    let (off, on) = (blurs(Mirror::truck(), 0.0, (0.1, 5.0)), blurs(Mirror::truck(), 0.0, (0.1, own)));
    println!("{off} and {on} mrad");
    assert!((18.0..26.0).contains(&(on / off)));
}
