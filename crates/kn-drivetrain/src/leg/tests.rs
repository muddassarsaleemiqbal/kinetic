use super::*;

/// A 150 kW leg's: three dogs 30 mm out, 12 mm wide and 6 mm deep, and a bush that holds 900 N·m.
fn leg() -> Leg {
    let dogs = Dogs {
        count: 3,
        gap: Radians::new(0.6),
        size: [0.03, 0.012, 0.006].map(Meters::new),
        sleeve: (Kilograms::new(0.4), KilogramMetersSquared::new(4e-4)),
        pushed: [250.0, 60.0].map(Newtons::new),
        steel: [1.5e9, 6e9].map(Pascals::new),
        holds: [0.05, 0.1],
    };
    let hub = Hub {
        twist: (NewtonMetersPerRadian::new(4e3), NewtonMeterSecondsPerRadian::new(1.0)),
        holds: (NewtonMeters::new(900.0), 0.6),
        burns: Joules::new(2e4),
    };
    Leg::new(dogs, hub)
}

fn side(speed: f64, torque: f64, inertia: f64) -> Side {
    Side {
        speed: RadiansPerSecond::new(speed),
        torque: NewtonMeters::new(torque),
        damping: NewtonMeterSecondsPerRadian::ZERO,
        inertia: KilogramMetersSquared::new(inertia),
    }
}

/// The gears at 0.8 kg·m² and the screw at 0.06, each turned by what is left of the last step.
fn runs(leg: &mut Leg, speeds: [f64; 2], torques: [f64; 2], asked: Gear, seconds: f64) -> (Vec<Turned>, [f64; 2]) {
    let h = 1.0 / 2_000.0;
    let mut speeds = speeds;
    let mut seen = Vec::new();
    let mut time = 0.0;
    while time < seconds {
        let sides = [side(speeds[0], torques[0], 0.8), side(speeds[1], torques[1], 0.06)];
        let out = leg.step(&sides[0], &sides[1], asked, Seconds::new(h));
        speeds = out.speeds.map(RadiansPerSecond::value);
        seen.push(out);
        time += h;
    }
    (seen, speeds)
}

/// At an idle of 40 rad/s the gap is 15 ms long, in which 250 N moves 0.4 kg 70 mm: it is in at the first try, and the blow on its hub is
/// `40 √(4000 · 0.0558)` = 598 N·m less what the rubber damps. At 400 rad/s it gets 0.7 mm in, and the 900 N·m its hub lets through needs 0.56: a new one takes it, one
/// with a quarter of a millimetre off its corners is thrown back, 191 times a second at 1.6 J, and has 1.7 mm off them after a second.
#[test]
fn it_goes_into_gear_at_an_idle_and_grinds_at_speed() {
    let mut new = leg();
    let (seen, _) = runs(&mut new, [40.0, 0.0], [0.0; 2], Gear::Ahead, 0.02);
    let most = seen.iter().map(|s| s.torque.value()).fold(0.0, f64::max);
    assert!(new.gear == Gear::Ahead && new.chipped == Meters::ZERO);
    assert!((0.9..1.0).contains(&(most / 598.0)), "{most}");
    assert!((new.drops(RadiansPerSecond::new(400.0)).value() - 7.03e-4).abs() < 1e-5);
    let _ = runs(&mut new, [40.0, 40.0], [0.0; 2], Gear::Neutral, 0.1);
    assert_eq!(new.gear, Gear::Neutral);
    new.chipped = Meters::new(2.5e-4);
    let mut raced = new;
    for _ in 0..2_000 {
        let _ = raced.step(&side(400.0, 0.0, 0.8), &side(0.0, 0.0, 0.06), Gear::Ahead, Seconds::new(5e-4));
    }
    assert_eq!(raced.gear, Gear::Neutral);
    assert!((raced.chipped.value() / 1.70e-3 - 1.0).abs() < 0.02, "{:?}", raced.chipped);
}

/// Pulling 300 N·m its dogs hold by 1 kN of friction and half that of taper, and a hand's 250 N does not bring them out; with the throttle back
/// it does. With a third of their depth rounded off they jump out by themselves under the same load.
#[test]
fn it_comes_out_of_gear_only_unloaded_until_its_dogs_are_rounded() {
    let mut leg = leg();
    let (_, speeds) = runs(&mut leg, [40.0, 40.0], [300.0, -300.0], Gear::Ahead, 0.5);
    let _ = runs(&mut leg, speeds, [300.0, -300.0], Gear::Neutral, 0.2);
    assert_eq!(leg.gear, Gear::Ahead);
    let mut eased = leg;
    let _ = runs(&mut eased, speeds, [0.0; 2], Gear::Neutral, 0.3);
    assert_eq!(eased.gear, Gear::Neutral);
    leg.chipped = Meters::new(0.002);
    let _ = leg.step(&side(40.0, 300.0, 0.8), &side(40.0, -300.0, 0.06), Gear::Ahead, Seconds::new(5e-4));
    assert_eq!(leg.gear, Gear::Neutral);
}

/// A screw stopped dead at 200 rad/s: the gears run on against the 540 N·m that the sliding bush carries, so they lose 67 rad/s in a tenth of
/// a second less what of its grip has burnt by then, `exp(−540 · 14 rad / 20 kJ)`, and never feel more than the 900 N·m it lets go at.
#[test]
fn a_screw_that_strikes_slips_on_its_hub() {
    let mut leg = leg();
    leg.gear = Gear::Ahead;
    let (mut gears, mut most) = (200.0, 0.0_f64);
    for _ in 0..200 {
        let out = leg.step(&side(gears, 0.0, 0.8), &side(0.0, 0.0, 1e6), Gear::Ahead, Seconds::new(5e-4));
        gears = out.speeds[0].value();
        most = most.max(out.torque.value());
    }
    assert!(most <= 900.0 && (133.0..160.0).contains(&gears), "{most} {gears}");
    assert!((leg.grip - 0.685).abs() < 0.03, "{}", leg.grip);
}
