use super::*;

/// A car's: 8 l/min through edges of 5.9 mm² that a twist of 4° closes, on 8 cm² of piston.
fn oil() -> Hydraulic {
    Hydraulic {
        piston: SquareMeters::new(8e-4),
        edge: SquareMeters::new(5.9e-6),
        closes: Radians::new(4.0_f64.to_radians()),
        relief: Pascals::new(1e7),
    }
}

const PUMP: CubicMetersPerSecond = CubicMetersPerSecond::new(8e-3 / 60.0);

/// Held still, the bridge gives `(Q/2CA)² (1/(1−x)² − 1/(1+x)²)`: by hand `(Q/2CA)²` is 152.5 kPa, 5.4 bar at half its twist and
/// 37.7 at four fifths, and ever more steeply. Turned either way it is the same.
#[test]
fn a_rotary_valve_helps_little_at_the_middle_and_much_past_it() {
    let still = MetersPerSecond::new(0.0);
    let at = |x: f64| oil().help(PUMP, Radians::new(x * 4.0_f64.to_radians()), still);
    let whole = 0.5 * 860.0 * (8e-3 / 60.0 / (2.0 * 0.6 * 5.9e-6)) * (8e-3 / 60.0 / (2.0 * 0.6 * 5.9e-6));
    for (x, by) in [(0.5, 4.0 - 1.0 / 2.25), (0.8, 25.0 - 1.0 / 3.24)] {
        let hand = whole * by * 8e-4;
        assert!((at(x).force / hand - 1.0).abs() < 1e-9 && (at(-x).force + hand).abs() < 1e-6, "{x} {}", at(x).force);
    }
    println!(
        "help {:.0}, {:.0}, {:.0} N at a tenth, half and four fifths",
        at(0.1).force,
        at(0.5).force,
        at(0.8).force
    );
    // Shut, its relief valve holds it.
    assert!((at(1.2).force - 8e3).abs() < 1e-6);
    // No pump, no help.
    assert!(oil().help(CubicMetersPerSecond::new(0.0), Radians::new(0.05), still).force.abs() < 1e-12);
}

/// A rack spun faster than its pump follows goes heavy: the pump fills 8 cm² at 167 mm/s.
#[test]
fn a_rack_outruns_a_slow_pump() {
    let twist = Radians::new(3.2_f64.to_radians());
    let help = |v: f64| oil().help(PUMP, twist, MetersPerSecond::new(v));
    assert!(
        help(0.05).force < 0.6 * help(0.0).force && help(0.17).force < 0.0,
        "{} {}",
        help(0.05).force,
        help(0.17).force
    );
    let slope = (help(0.049).force - help(0.051).force) / 2e-3;
    assert!((help(0.05).damping / slope - 1.0).abs() < 1e-2, "{} {slope}", help(0.05).damping);
}

/// A motor's program: nothing under its threshold, all it has at its full torque parked, less at speed, and its power's worth
/// when it is spun; nothing without current.
#[test]
fn a_motor_helps_by_its_program_and_its_power() {
    let e = Electric {
        most: Newtons::new(9e3),
        power: Watts::new(700.0),
        windings: Watts::new(500.0),
        from: NewtonMeters::new(0.5),
        full: NewtonMeters::new(5.0),
        halves: MetersPerSecond::new(15.0),
        geared: Kilograms::new(250.0),
    };
    let bar = NewtonMetersPerRadian::new(115.0);
    let help = |t: f64, v: f64, u: f64, live: bool| {
        e.help((NewtonMeters::new(t), bar), MetersPerSecond::new(v), MetersPerSecond::new(u), live)
    };
    assert!(help(0.4, 0.0, 0.0, true).force == 0.0 && help(5.0, 0.0, 0.0, false) == Help::default());
    assert!(
        (help(5.0, 0.0, 0.0, true).force - 9e3).abs() < 1e-9 && (help(-5.0, 0.0, 0.0, true).force + 9e3).abs() < 1e-9
    );
    assert!((help(5.0, 15.0, 0.0, true).force - 4.5e3).abs() < 1e-9);
    // 700 W at 140 mm/s is 5 kN.
    assert!((help(5.0, 0.0, 0.14, true).force - 5e3).abs() < 1e-9);
    assert!((help(5.0, 0.0, 0.0, true).power - 500.0).abs() < 1e-9);
    let slope = (help(3.0 + 115e-6, 5.0, 0.0, true).force - help(3.0, 5.0, 0.0, true).force) / 1e-6;
    assert!((help(3.0, 5.0, 0.0, true).rises / slope - 1.0).abs() < 1e-3);
}

/// The bar's torque runs on into its stops.
#[test]
fn a_torsion_bar_stands_on_its_stops() {
    let r = Rack {
        turn: Meters::new(0.05),
        travel: Meters::new(0.075),
        mass: Kilograms::new(3.0),
        friction: Newtons::new(150.0),
        bar: NewtonMetersPerRadian::new(115.0),
        stops: Radians::new(0.1),
        inertia: KilogramMetersSquared::new(0.035),
        drag: NewtonMeters::new(0.3),
    };
    assert!((r.torque(Radians::new(-0.05)).0.value() + 5.75).abs() < 1e-12);
    assert!((r.torque(Radians::new(0.102)).0.value() - (11.5 + 50.0 * 0.23)).abs() < 1e-9);
    // 7.96 mm a radian: 1 N·m at the wheel is 126 N at the rack.
    assert!((1.0 / r.reach() - 125.66).abs() < 0.01);
}
