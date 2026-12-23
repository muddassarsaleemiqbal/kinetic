//! A pickup's bonnet lifted and let go of.

use super::*;

const DT: Seconds = Seconds::new(1.0 / 240.0);

fn air(celsius: f64, wind: f64) -> Air {
    Air { warm: Kelvin::from_celsius(celsius).unwrap(), wind: MetersPerSecond::new(wind) }
}

/// Lifted in `air` on struts with `left` of their gas under `snow` kg/m², and let go of: where it is 25 s after.
fn lifted(left: f64, snow: f64, air: Air) -> (Bonnet, Lies) {
    let mut b = Bonnet::pickup();
    b.strut.left = left;
    b.snow = KilogramsPerSquareMeter::new(snow);
    b.try_it();
    for _ in 0..240 * 25 {
        b.step(air, DT);
    }
    println!("{left} {snow} {air:?}: {:.1}° {:?}, slam {:.2} m/s", b.angle.to_degrees(), b.lies(), b.slammed);
    (b, b.lies())
}

/// New struts take it over from the hand half way and hold it up, at 20 °C and at −30. With seven tenths of their gas they do so on a mild day and no longer at −20 °C: then it stays up a moment and comes down on its latch at 2 m/s. With
/// six tenths they do not hold it at all.
#[test]
fn old_struts_let_it_fall_in_the_cold() {
    let calm = |left: f64, celsius: f64| lifted(left, 0.0, air(celsius, 0.0));
    let (up, _) = calm(1.0, 20.0);
    assert!(up.lies() == Lies::Up && (0.7..0.95).contains(&up.angle().value()));
    assert_eq!([calm(1.0, -30.0).1, calm(0.7, 20.0).1], [Lies::Up, Lies::Up]);
    let (fell, lies) = calm(0.7, -20.0);
    assert!(lies == Lies::Shut && (1.5..3.0).contains(&fell.slammed().value()));
    assert_eq!(calm(0.6, 20.0).1, Lies::Shut);
}

/// Half way up, by hand: the struts' two pushes on their levers and the steel's weight.
#[test]
fn the_struts_take_over_half_way() {
    let s = Bonnet::pickup().strut;
    let warm = Kelvin::from_celsius(20.0).unwrap();
    let carries = |degrees: f64| {
        let (long, arm) = lever(degrees.to_radians());
        let gas = s.gas(Meters::new(s.long.value() - long), warm).0.value();
        2.0 * gas * arm / (STEEL * G * MIDDLE * degrees.to_radians().cos())
    };
    let [low, half, high] = [2.0, 23.0, 45.0].map(carries);
    println!("{low} {half} {high}");
    assert!(low < 0.35 && (0.85..1.3).contains(&half) && high > 1.3);
}

/// Five kilograms of snow to the square metre are lifted with it and slide off. Twenty are more than an arm can lift. A near gale from behind shuts it, and one onto its front does not.
#[test]
fn snow_and_wind_count() {
    let (light, up) = lifted(1.0, 5.0, air(-5.0, 0.0));
    assert!(up == Lies::Up && light.snow.value() <= 0.0);
    let (deep, shut) = lifted(1.0, 20.0, air(-5.0, 0.0));
    assert!(shut == Lies::Shut && deep.snow.value() > 19.0);
    assert_eq!([-8.0, -16.0, 16.0].map(|w| lifted(1.0, 0.0, air(20.0, w)).1), [Lies::Up, Lies::Shut, Lies::Up]);
}

/// A hand pulls it shut again, however good its struts are.
#[test]
fn a_hand_pulls_it_shut() {
    let (mut b, _) = lifted(1.0, 0.0, air(20.0, 0.0));
    b.try_it();
    for _ in 0..240 * 5 {
        b.step(air(20.0, 0.0), DT);
    }
    assert!(b.lies() == Lies::Shut && b.hand() == Hand::Off && b.strut.ran.value() > 0.5);
}
