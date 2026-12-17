//! A sag curve and a cant ramp by hand.

use kn_units::Meters;

use super::*;

#[test]
fn a_sag_curve_bottoms_out_where_its_grade_is_level() {
    // −2 % to +3 % over 200 m after 50 m of −2 % tangent from 100 m: r = 0.05 / 200.
    let profile = Profile::new(
        Meters::new(100.0),
        -0.02,
        &[Grade { length: Meters::new(50.0), end: -0.02 }, Grade { length: Meters::new(200.0), end: 0.03 }],
    )
    .unwrap();
    let (y, g) = profile.at(Meters::new(50.0));
    assert!((y.value() - 99.0).abs() < 1e-12 && (g + 0.02).abs() < 1e-15);
    // Lowest at −g₀ / r = 80 m into the curve: 99 − 1.6 + 0.8.
    let (y, g) = profile.at(Meters::new(130.0));
    assert!((y.value() - 98.2).abs() < 1e-12 && g.abs() < 1e-15, "{y} {g}");
    // Its middle: 99 − 2 + 1.25; its end at +3 %, held there past it.
    let (y, _) = profile.at(Meters::new(150.0));
    assert!((y.value() - 98.25).abs() < 1e-12);
    let (_, g) = profile.at(Meters::new(400.0));
    assert!((g - 0.03).abs() < 1e-15);
    assert!(Profile::new(Meters::new(0.0), 0.0, &[Grade { length: Meters::new(-1.0), end: 0.0 }]).is_none());
}

#[test]
fn a_cant_runs_off_linearly_along_its_transition() {
    // 150 mm of cant over a 60 m transition from station 20 m.
    let cant = Ramp::new(vec![(Meters::new(20.0), Meters::new(0.0)), (Meters::new(80.0), Meters::new(0.150))]).unwrap();
    assert!((cant.at(Meters::new(40.0)).value() - 0.050).abs() < 1e-15);
    assert_eq!(cant.at(Meters::new(0.0)), Meters::new(0.0));
    assert_eq!(cant.at(Meters::new(200.0)), Meters::new(0.150));
    assert_eq!(Ramp::constant(Meters::new(0.01)).at(Meters::new(5.0)), Meters::new(0.01));
    assert!(Ramp::new(vec![(Meters::new(5.0), Meters::new(0.0)), (Meters::new(5.0), Meters::new(1.0))]).is_none());
}
