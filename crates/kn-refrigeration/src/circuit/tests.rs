use super::*;

const TURNS: f64 = 2_000.0 * core::f64::consts::PI / 30.0;

fn celsius(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap()
}

fn air(flow: f64, t: f64, damp: f64) -> Blown {
    Blown { flow: KilogramsPerSecond::new(flow), at: celsius(t), damp }
}

/// On, its engine at 2,000 rpm, a 35 °C day of 40 % damp (14 g/kg) blown in whole and drawn through its condenser at speed.
fn hot_day() -> Runs {
    Runs {
        on: true,
        speed: RadiansPerSecond::new(TURNS),
        inside: air(0.12, 35.0, 0.0141),
        outside: air(0.7, 35.0, 0.0141),
    }
}

fn run(c: &mut Circuit, runs: &Runs, seconds: f64) -> Blown {
    c.step(runs, Seconds::new(seconds))
}

/// Ten minutes in: its books close, its valve holds a few kelvins of superheat with clear liquid behind it, and the air comes out cold and
/// drier. By hand, from the pressures it settles at: `V N η ρ` of vapour, each kilogram taking in `h_g + c_p·SH − h_f`.
#[test]
fn it_cools_and_dries_a_hot_day() {
    let mut c = Circuit::new(CircuitSpec::PICKUP, celsius(35.0));
    let out = run(&mut c, &hot_day(), 600.0);
    let r = c.reading();
    println!("{r:.4?}\n{out:.4?}");
    let [takes, gives] = r.heat.map(Watts::value);
    let shaft = (r.torque.value() - DRAGS) * TURNS;
    assert!(r.engaged && (gives / (takes + shaft) - 1.0).abs() < 0.02, "{takes} + {shaft} = {gives}");
    let [cold, hot] = r.boils;
    let density = fluid::vapour(cold) * cold.value() / (cold.value() + r.superheat);
    let fills = 0.88 - 0.04 * (det::pow(r.pressures[1].value() / r.pressures[0].value(), 1.0 / 1.07) - 1.0);
    let flow = 160e-6 * TURNS / TAU * fills * density;
    let each = fluid::settled(cold) + fluid::latent(cold) + 950.0 * r.superheat - fluid::settled(hot);
    assert!((takes / (flow * each) - 1.0).abs() < 0.02, "{takes} W for {flow} kg/s of {each} J");
    assert!((3.0..11.0).contains(&r.superheat) && r.clear > 0.99, "{r:?}");
    assert!(out.at.value() < celsius(16.0).value() && out.damp < 0.011 && r.dries.value() > 2e-4, "{out:?}");
}

/// The heat it takes in over a minute, W, second by second.
fn takes(c: &mut Circuit) -> f64 {
    let mut sum = 0.0;
    for _ in 0..60 {
        run(c, &hot_day(), 1.0);
        sum += c.reading().heat[0].value() / 60.0;
    }
    sum
}

/// With a quarter of its charge left bubbles stand in the sight glass, its vapour runs far past boiling, and its clutch comes and goes; all but a tenth of it
/// gone, its low guard keeps the clutch out.
#[test]
fn it_fails_as_its_charge_leaks_away() {
    let mut c = Circuit::new(CircuitSpec::PICKUP, celsius(35.0));
    run(&mut c, &hot_day(), 300.0);
    let (full, whole) = (c.reading(), takes(&mut c));
    while c.reading().charge.value() > 0.16 {
        c.leak(SquareMeters::new(1e-7), Seconds::new(1.0));
        run(&mut c, &hot_day(), 1.0);
    }
    run(&mut c, &hot_day(), 300.0);
    let (low, left) = (c.reading(), takes(&mut c));
    println!("{whole} W, then {left} W\n{low:.3?}");
    assert!(low.clear < 0.9 && left < 0.75 * whole && low.superheat > 2.0 * full.superheat, "{left}: {low:?}");
    for _ in 0..60 {
        c.leak(SquareMeters::new(1e-5), Seconds::new(1.0));
        run(&mut c, &hot_day(), 1.0);
    }
    run(&mut c, &hot_day(), 60.0);
    let gone = c.reading();
    assert!(!gone.engaged && gone.heat[0].value() < 100.0, "{gone:?}");
}

/// With its condenser's fan dead its high side climbs until its guard drops the clutch, over and over.
/// In frost its low guard never lets it in. And with its fins' switch bridged on a damp mild day it freezes itself shut, and thaws when switched off.
#[test]
fn its_switches_guard_it() {
    let mut c = Circuit::new(CircuitSpec::PICKUP, celsius(35.0));
    let still = Runs { outside: air(0.02, 35.0, 0.014), ..hot_day() };
    let (mut most, mut trips) = (0.0_f64, 0);
    for _ in 0..3_000 {
        let before = c.reading().engaged;
        run(&mut c, &still, 0.1);
        most = most.max(c.reading().pressures[1].value());
        trips += i32::from(before && !c.reading().engaged);
    }
    assert!(trips > 2 && (3.2e6..3.4e6).contains(&most), "{trips} trips, {most} Pa");

    let mut c = Circuit::new(CircuitSpec::PICKUP, celsius(-5.0));
    let frost = Runs { inside: air(0.12, -5.0, 0.002), outside: air(0.7, -5.0, 0.002), ..hot_day() };
    run(&mut c, &frost, 60.0);
    assert!(!c.reading().engaged, "{:?}", c.reading());

    let bridged = CircuitSpec { fins: [0.0, 1.0], ..CircuitSpec::PICKUP };
    let mild = Runs { inside: air(0.05, 18.0, 0.0117), outside: air(0.7, 18.0, 0.0117), ..hot_day() };
    let mut c = Circuit::new(bridged, celsius(18.0));
    let mut good = Circuit::new(CircuitSpec::PICKUP, celsius(18.0));
    let (shut, keeps) = (run(&mut c, &mild, 3_600.0), run(&mut good, &mild, 3_600.0));
    println!("{:.3?}\n{:.3?}", c.reading(), good.reading());
    assert!(shut.flow.value() < 0.3 * keeps.flow.value() && good.reading().frost.value() < 0.05, "{shut:?} {keeps:?}");
    run(&mut c, &Runs { on: false, ..mild }, 3_600.0);
    assert!(c.reading().frost.value() < 1e-6, "{:?}", c.reading());
}
