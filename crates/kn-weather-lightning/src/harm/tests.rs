use super::*;

fn near(value: f64, expected: f64) -> bool {
    (value / expected - 1.0).abs() < 1e-3
}

/// Steel takes 7,854 × (434 × 1,517.85 + 247,000) = 7.114 GJ/m³ to melt. A positive flash's 80 C leave 700 J, 98.4 mm³, a
/// hemisphere of 3.608 mm: through 3 mm with a hole of π (3.608² − 3²) = 12.63 mm², and not through 4 mm, which takes 109 C.
/// The paper's own case: 4.991 C melt 16.755 mm³ of aluminium, 2 mm deep (1 % on its constants).
#[test]
fn a_flash_burns_through_thin_steel_and_not_thick() {
    let mm = |t: f64| Meters::new(t * 1e-3);
    let steel = Metal::STEEL;
    assert!(near(steel.melted(Coulombs::new(80.0)).value(), 3.6084e-3));
    assert!(near(steel.hole(Coulombs::new(80.0), mm(3.0)).unwrap().value(), 12.63e-6));
    assert!(steel.hole(Coulombs::new(80.0), mm(4.0)).is_none() && steel.hole(Coulombs::new(110.0), mm(4.0)).is_some());
    assert!((Metal::ALUMINIUM.melted(Coulombs::new(4.991)).value() / 2.0e-3 - 1.0).abs() < 0.01);
}

/// 31 kA into moist soil: ρ I / 2π = 493.4 kV·m. 5 m off a pace takes 493.4 (1/5 − 1/6) = 16.45 kV, which drives 16,446 /
/// 1,600 = 10.28 A, 741 µC and 3.81 J: the legs go. 20 m off it is 1.175 kV, 0.734 A and 53 µC, only felt. Against the
/// channel, 1.2 m off, the 492 J that pass still leave the heart 0.8 J.
#[test]
fn a_stroke_near_by_drops_a_person_and_one_far_off_does_not() {
    let stroke = Stroke { peak: Amps::new(31.0e3), positive: false };
    let at = |away: f64| Shock::step(&stroke, Earth::Moist, Meters::new(away));
    let five = at(5.0);
    assert!(near(five.across.value(), 16_446.0) && near(five.current.value(), 10.279), "{five:?}");
    assert!(near(five.charge.value(), 741.5e-6) && near(five.energy.value(), 3.811), "{five:?}");
    assert_eq!([five, at(20.0), at(1.2)].map(|s| s.harm()), [Harm::Falls, Harm::Felt, Harm::Falls]);
    assert!(near(at(1.2).energy.value(), 492.1));
}
