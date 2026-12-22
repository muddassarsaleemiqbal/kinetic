//! Hail against hand calculations and the one published test its dents are set by.

use kn_impact::glazing::{Glazing, Kind, Pane};
use kn_impact::{Character, Panel};
use kn_units::{Joules, KilogramsPerSquareMeterSecond, Meters, Pascals, Seconds, SquareMeters};
use kn_weather::Hailfall;

use super::{Battered, DENTS, SPRINGS, energy, stones};

/// Sheet of `thickness` m and `yields` Pa, 0.3 m to its stiffeners.
fn sheet(thickness: f64, yields: f64) -> Panel {
    Panel {
        thickness: Meters::new(thickness),
        yield_strength: Pascals::new(yields),
        ultimate: Pascals::new(1.5 * yields),
        ductility: 0.25,
        crease: 0.0,
        reach: Meters::new(0.3),
        character: Character::Ductile,
    }
}

/// The published test: 25 J of stone leaves 4.84 mm in 0.55 mm sheet of 320 MPa.
#[test]
fn a_dent_is_as_deep_as_the_one_measured() {
    let depth = sheet(0.55e-3, 320e6).deepen(Meters::ZERO, Joules::new(25.0 * DENTS - SPRINGS)).value();
    assert!((depth / 4.84e-3 - 1.0).abs() < 0.03, "{depth} m");
}

/// A 25 mm stone weighs 7.36 g, falls at 20.2 m/s and lands with 1.50 J. In 60 mm/h the slope is 298.4 1/m, by hand
/// (`(7.9e9 × 0.5236 × 900 × 127.8 × 11.632 / 0.016 667)^(1/7.08)`), so the stones of a centimetre and over bring down of the
/// rate what the incomplete gamma function leaves between `Λ D` = 2.98 and 14.9: 74.3 %, and the stones drawn over 400 m² for a minute weigh
/// that within the scatter of their count.
#[test]
fn what_lands_adds_up_to_the_rate() {
    assert!((energy(Meters::new(0.025)).value() - 1.503).abs() < 5e-3, "{}", energy(Meters::new(0.025)));
    let fall = Hailfall { rate: KilogramsPerSquareMeterSecond::new(60.0 / 3_600.0), largest: Meters::new(0.05) };
    let mass = |d: f64| 900.0 * core::f64::consts::FRAC_PI_6 * d * d * d;
    let mut landed = 0.0;
    for step in 0..6_000 {
        let on = stones(&fall, SquareMeters::new(4.0), Seconds::new(1.0), (3, 1, step));
        assert!(on.iter().all(|s| (0.01..0.05).contains(&s.diameter.value())));
        landed += on.iter().map(|s| mass(s.diameter.value())).sum::<f64>();
    }
    let share = landed / (60.0 / 3_600.0 * 4.0 * 6_000.0);
    assert!((share - 0.743).abs() < 0.03, "{share}");
}

/// Five minutes of 60 mm/h on a pickup's 0.7 mm roof: stones of up to 20 mm leave no mark on it or its glass; a storm that carries
/// 60 mm leaves dents, some past a millimetre, and a cracked windscreen, whose laminated glass gives at 5 J, a 34 mm stone.
#[test]
fn small_hail_marks_a_car_and_large_hail_breaks_its_glass() {
    let under = |largest: f64, glass: Kind| {
        let area = SquareMeters::new(2.5);
        let mut car = Battered::new((sheet(0.7e-3, 210e6), area), (Glazing::new(glass), SquareMeters::new(1.0)));
        let fall = Hailfall { rate: KilogramsPerSquareMeterSecond::new(60.0 / 3_600.0), largest: Meters::new(largest) };
        for step in 0..300 {
            car.stand(&fall, Seconds::new(1.0), (11, 4, step));
        }
        car
    };
    let screen = Kind::Laminated { crack: 5.0, tear: 250.0 };
    let small = under(0.020, screen);
    assert!(small.dents == 0 && small.glass.pane == Pane::Intact, "{small:?}");
    let large = under(0.060, screen);
    assert!((10..300).contains(&large.dents) && large.deepest.value() > 1.0e-3, "{large:?}");
    assert!(matches!(large.glass.pane, Pane::Cracked { .. }), "{large:?}");
}
