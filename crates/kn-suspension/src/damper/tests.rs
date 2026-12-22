use super::*;

/// The paper's (arXiv 2208.06343, table A1): 49.6 mm on a 17.97 mm rod, 10 bar over 197 ml, 3.9 mm² of bleed.
fn paper() -> Damper {
    let valve = |crack: f64| Valve { crack: Pascals::new(crack), opens: 6e-11, ports: SquareMeters::new(2e-4) };
    Damper {
        bore: Meters::new(0.0496),
        rod: Meters::new(0.017_97),
        pressure: Pascals::new(1e6),
        gas: CubicMeters::new(2.806e-3 * 0.070_11),
        bleed: SquareMeters::new(3.9e-6),
        rebound: valve(6e5),
        bump: valve(2e5),
        foot: None,
        gap: Meters::new(3e-5),
        friction: 22.25,
        body: Meters::new(0.35),
    }
}

fn kelvin(t: f64) -> Kelvin {
    Kelvin::new(t).unwrap()
}

fn at(d: &Damper, v: f64, t: f64) -> f64 {
    d.push(Meters::new(0.0), MetersPerSecond::new(v), Oil::full(kelvin(t))).1
}

/// Slow, only the bleed is open: `Δp = ½ ρ (A₁ v / (C_d A_b))²`, by hand 0.294 MPa at 40 mm/s and 494 N on the ring. The rod
/// at rest is pushed out by 228 N of gas.
#[test]
fn a_slow_damper_is_its_bleed() {
    let mut d = paper();
    d.gap = Meters::new(0.0);
    let hand = |v: f64| 0.5 * 830.0 * (1.6787e-3 * v / (0.6 * 3.9e-6)) * (1.6787e-3 * v / (0.6 * 3.9e-6)) * 1.6787e-3;
    let got = -at(&d, -0.04, 288.0) - 22.25;
    assert!((got / hand(0.04) - 1.0).abs() < 0.03, "{got} {}", hand(0.04));
    let rest = d.push(Meters::new(0.0), MetersPerSecond::new(0.0), Oil::full(kelvin(288.0))).0;
    assert!((rest.force - 227.9).abs() < 1.0, "{}", rest.force);
    // Its gas is a soft spring: 1.4 × 1 MPa × A² / V = 458 N/m.
    assert!((rest.stiffness - 457.7).abs() < 1.0, "{}", rest.stiffness);
}

/// Past its crack pressure it gives way: ten times the speed is twice the force, not a hundred times. Its slope is its own.
#[test]
fn a_fast_damper_blows_off() {
    let d = paper();
    let [slow, fast] = [0.05, 0.5].map(|v| -at(&d, -v, 288.0));
    println!("rebound {slow:.0} N at 0.05 m/s, {fast:.0} N at 0.5; bump {:.0} N at 0.5", at(&d, 0.5, 288.0));
    assert!((1.5..2.5).contains(&(fast / slow)), "{slow} {fast}");
    let d = Damper { friction: 0.0, ..d };
    for v in [-0.8, -0.3, -0.02, 0.02, 0.3] {
        let push = |v: f64| d.push(Meters::new(0.0), MetersPerSecond::new(v), Oil::full(kelvin(300.0))).0;
        let slope = (push(v + 1e-4).force - push(v - 1e-4).force) / 2e-4;
        assert!((push(v).damping / slope - 1.0).abs() < 0.02, "{v}: {} {slope}", push(v).damping);
    }
}

/// Squeezed hard its low side can fall by its gas pressure and no more, 10 bar on the ring; having lost its oil, by less. A
/// foot valve holds it up.
#[test]
fn a_damper_cavitates_and_a_foot_valve_or_its_gas_stops_it() {
    let mut d = paper();
    d.bump = Valve { crack: Pascals::new(3e6), ..d.bump };
    let most = at(&d, 1.5, 288.0) - 22.25;
    assert!((most - 1.6787e-3 * 1e6).abs() < 1.0, "{most}");
    let leaked = Oil { lost: d.gas, ..Oil::full(kelvin(288.0)) };
    let weak = d.push(Meters::new(0.0), MetersPerSecond::new(1.5), leaked).1 - 22.25;
    assert!((weak / most - libm::pow(0.5, 1.4)).abs() < 1e-6, "{weak}");
    d.foot = Some((
        Valve { crack: Pascals::new(3e6), opens: 6e-11, ports: SquareMeters::new(2e-4) },
        SquareMeters::new(1e-6),
    ));
    assert!(at(&d, 1.5, 288.0) > 2.0 * most);
}

/// Worked for ten minutes at 30 mm and 2 Hz it heats, and holds less where its bleed and the gap carry it, under its crack
/// pressure; in the cold it holds more. All its work ends in its heat and the air's.
#[test]
fn a_worked_damper_heats_and_fades() {
    let d = paper();
    let (mut oil, dt) = (Oil::full(kelvin(293.0)), 1.0 / 240.0);
    let (mut given, mut warmer) = (0.0, 0.0);
    for k in 0..144_000_u32 {
        let phase = 2.0 * core::f64::consts::TAU * f64::from(k) * dt;
        let v = 0.03 * 2.0 * core::f64::consts::TAU * libm::cos(phase);
        let (_, held) = d.push(Meters::new(0.03 * libm::sin(phase)), MetersPerSecond::new(v), oil);
        given += held * v * dt;
        warmer += (oil.temperature.value() - 293.0) * dt;
        d.warm(&mut oil, Joules::new(held * v * dt), Seconds::new(dt), (kelvin(293.0), MetersPerSecond::new(5.0)));
    }
    let [cold, cool, hot] = [243.0, 293.0, oil.temperature.value()].map(|t| -at(&d, -0.03, t));
    println!(
        "{:.0} W warm it to {hot_t:.0} K; at 0.03 m/s {cold:.0}, {cool:.0}, {hot:.0} N",
        given / 600.0,
        hot_t = oil.temperature.value()
    );
    assert!(oil.temperature.value() > 330.0 && hot < 0.9 * cool && cold > 1.05 * cool, "{cold} {cool} {hot}");
    // What it took is in it or in the air: 24.7 W/(m²·K) of its shell.
    let [heat, shell] = d.mass();
    let kept = heat * (oil.temperature.value() - 293.0) + (5.7 + 3.8 * 5.0) * shell * warmer;
    assert!((kept / given - 1.0).abs() < 1e-3, "{kept} {given}");
}
