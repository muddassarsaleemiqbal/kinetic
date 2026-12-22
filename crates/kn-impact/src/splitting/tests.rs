//! A wedge in a log against a published test and its own beam by hand.

use kn_units::Meters;

use super::{Log, Wood};

/// The most a log takes, N, and where the wedge stood when it fell apart, m.
fn takes(log: Log) -> (f64, f64) {
    let (mut log, mut most) = (log, 0.0_f64);
    for k in 1..20_000 {
        let x = Meters::new(1e-4 * f64::from(k));
        most = most.max(log.push(x).0.value());
        log.go(x);
        if log.split() {
            return (most, x.value());
        }
    }
    panic!("it never fell apart")
}

fn log(wood: Wood, diameter: f64) -> Log {
    Log::new(wood, Meters::new(diameter), Meters::new(0.85), 0.3153)
}

/// Beech and spruce, 0.85 m long, by a 35° wedge: 20.2 and 22.0 kN at 30 cm, which their toughness was found from, to 3 %; 26.0 and 36.7
/// kN at 35 cm, which it was not: beech within 5 %, and spruce, whose line in the test is the steep one, a quarter under.
#[test]
fn logs_take_what_they_took_in_the_test() {
    for (wood, at30, at35, off) in [(Wood::BEECH, 20.2, 26.0, 0.05), (Wood::SPRUCE, 22.0, 36.7, 0.27)] {
        let ((a, x), (b, _)) = (takes(log(wood, 0.30)), takes(log(wood, 0.35)));
        println!("{:.1} kN for {at30}, {:.1} for {at35}; apart at {:.0} mm", a / 1e3, b / 1e3, 1e3 * x);
        assert!((a / 1e3 / at30 - 1.0).abs() < 0.03 && (b / 1e3 / at35 - 1.0).abs() < off);
    }
}

/// Ten times the energy at a knot is √10 of the push; and half way to where it runs the push is half.
#[test]
fn knots_make_a_log_hard_to_split() {
    let ((clear, soon), (knotty, late)) = (takes(log(Wood::BEECH, 0.3)), takes(log(Wood::BEECH, 0.3).knotty(10.0)));
    println!("{:.0} kN clear, {:.0} kN knotty; {soon:.3} and {late:.3} m in", clear / 1e3, knotty / 1e3);
    assert!((knotty / clear / 10f64.sqrt() - 1.0).abs() < 0.02 && late > 2.0 * soon);
    let l = log(Wood::BEECH, 0.3);
    let [a, b] = [5e-4, 1e-3].map(|x| l.push(Meters::new(x)));
    assert!((b.0.value() / a.0.value() - 2.0).abs() < 1e-9 && (a.1 - a.0.value() / 5e-4).abs() < 1e-3);
}

/// The slope is the push's own, running and not.
#[test]
fn the_push_has_its_slope() {
    let l = log(Wood::SPRUCE, 0.3);
    for x in [4e-4, 4e-3, 0.05] {
        let at = |x: f64| l.push(Meters::new(x)).0.value();
        let numeric = (at(x + 1e-7) - at(x - 1e-7)) / 2e-7;
        assert!((l.push(Meters::new(x)).1 - numeric).abs() < 1e-3 * numeric.abs(), "{x}");
    }
}
