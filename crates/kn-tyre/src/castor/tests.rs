//! A castor against Routh's rule and the cubic's own rate of growth, by hand.

use super::*;

/// A light single's nosewheel: 0.12 kg·m² about its leg, 5 cm behind it, on a 6.00-6 tyre.
const LEG: Castor = Castor {
    trail: Meters::new(0.05),
    relaxation: Meters::new(0.28),
    inertia: KilogramMetersSquared::new(0.12),
    damper: NewtonMeterSecondsPerRadian::new(0.0),
    spring: NewtonMetersPerRadian::new(0.0),
    stop: Radians::new(0.5),
};
const TYRE: Brush = Brush {
    slip_stiffness: Newtons::new(40_000.0),
    cornering_stiffness: Newtons::new(25_000.0),
    friction: [0.8; 2],
    half_length: Meters::new(0.06),
};

/// The most `leg` turns to either side in each of ten stretches of 0.1 s, drawn ahead at `speed` from a turn of a thousandth.
fn swings(leg: &Castor, speed: f64) -> Vec<f64> {
    let mut swing = Swing { angle: Radians::new(1.0e-3), ..Swing::default() };
    let still = RadiansPerSecond::new(0.0);
    let drawn =
        Drawn { ahead: MetersPerSecond::new(speed), port: MetersPerSecond::ZERO, yaw: still, steer: Radians::new(0.0) };
    let mut most = |_| {
        (0..24).fold(0.0_f64, |most, _| {
            let _ = leg.step(&mut swing, (&TYRE, Newtons::new(3_000.0), 0.8), &drawn, Seconds::new(1.0 / 240.0));
            most.max(swing.angle.value().abs())
        })
    };
    (0..10).map(&mut most).collect()
}

/// At 25 m/s it shimmies till it beats on its stops; a tenth more damper than Routh's rule asks stops it and a tenth less lets it grow; so does a
/// trail a tenth longer or shorter than the relaxation length, with no damper at all.
#[test]
fn it_shimmies_where_rouths_rule_says() {
    let free = swings(&LEG, 25.0);
    println!("{free:?}");
    assert!(free[0] < 0.01 && free[9] > 0.49, "{free:?}");
    let grows = |leg: &Castor| {
        let s = swings(leg, 25.0);
        s[6] / s[3]
    };
    let asks = LEG.asks(MetersPerSecond::new(25.0), TYRE.cornering_stiffness, Meters::new(0.02));
    let with = |share: f64| Castor { damper: asks * share, ..LEG };
    let [less, more] = [0.9, 1.1].map(|share| grows(&with(share)));
    println!("{asks:?}: {less} {more}");
    assert!(less > 1.0 && more < 1.0, "asked for {asks:?}, a tenth less {less} and more {more}");
    let long = |share: f64| Castor { trail: LEG.relaxation * share, ..LEG };
    let [less, more] = [0.9, 1.1].map(|share| grows(&long(share)));
    assert!(less > 1.0 && more < 1.0, "a trail a tenth shorter {less} and longer {more}");
}

/// Steered by its spring at a walk, it goes where it is steered, and its damper and spring push its chassis back the other way.
#[test]
fn it_goes_where_its_spring_steers_it() {
    let leg =
        Castor { damper: NewtonMeterSecondsPerRadian::new(15.0), spring: NewtonMetersPerRadian::new(20_000.0), ..LEG };
    let mut swing = Swing::default();
    let (still, steer) = (RadiansPerSecond::new(0.0), Radians::new(0.1));
    let drawn = Drawn { ahead: MetersPerSecond::new(5.0), port: MetersPerSecond::ZERO, yaw: still, steer };
    let mut given = Given { across: Newtons::new(0.0), moment: NewtonMeters::new(0.0) };
    for _ in 0..240 {
        given = leg.step(&mut swing, (&TYRE, Newtons::new(3_000.0), 0.8), &drawn, Seconds::new(1.0 / 240.0));
    }
    let left = 20_000.0 * (0.1 - swing.angle.value());
    println!("{swing:?} {given:?} {left}");
    assert!(given.across.value() > 1_000.0 && (swing.angle.value() - 0.1).abs() < 0.01, "{swing:?} {given:?}");
    assert!((given.moment.value() + left).abs() < 1.0, "{given:?} against {left}");
}
