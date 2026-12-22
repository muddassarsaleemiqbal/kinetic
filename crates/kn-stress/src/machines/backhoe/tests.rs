//! The backhoe loader's hydraulics, all on one pump.

use super::{Backhoe, Function};

fn machine() -> Backhoe {
    let mut b = Backhoe::new().unwrap();
    b.run(1.0);
    b
}

/// Its lift goes up at what the pump gives over its bore; turned hard at the same time, the steering has its 35 L/min, or near it, and the
/// lift the rest, so it slows and the wheels do not.
#[test]
fn its_steering_comes_before_its_loader() {
    let mut b = machine();
    b.steer(1.0);
    b.run(0.8);
    let alone = b.reading();
    b.steer(0.0);
    b.tip(Function::Lift, 1.0);
    b.run(1.5);
    let lifts = b.reading();
    b.steer(-1.0);
    b.run(0.8);
    let both = b.reading();
    println!("alone {alone:.2?}\nlifts {lifts:.2?}\nboth {both:.2?}");
    let area = core::f64::consts::FRAC_PI_4 * 0.115 * 0.115;
    assert!((lifts.rams[1].1 * area * 6e4 / lifts.shares[1] - 1.0).abs() < 0.05);
    assert!(alone.shares[0] > 28.0 && both.shares[0] > 28.0 && both.shares[1] < lifts.shares[1] - 25.0);
    assert!(both.rams[1].1 < 0.8 * lifts.rams[1].1 && both.rams[1].1 > 0.0 && both.settled);
}

/// Lowered, it presses its bucket down with the pump and lifts the machine's nose; floating, the bucket rests with its own weight and no oil
/// holds it. Dumped past its detent, the bucket's rod goes more than twice as fast.
#[test]
fn it_floats_and_regenerates() {
    let mut b = machine();
    b.tip(Function::Lift, 1.0);
    b.run(1.5);
    b.tip(Function::Lift, -2.0);
    b.run(6.0);
    let r = b.reading();
    println!("floats {r:.2?}");
    assert!(r.spools[0] < -1.9 && r.holds[0].abs() < 4.0 && r.rams[1].0 < 0.041 && r.rams[1].1.abs() < 1e-3);
    let dumps = |lever: f64| {
        let mut b = machine();
        b.tip(Function::Bucket, lever);
        b.run(0.9);
        b.reading().rams[2].1
    };
    let (plain, quick) = (dumps(1.0), dumps(2.0));
    println!("dumps at {plain:.3} and {quick:.3} m/s");
    assert!(quick / plain > 2.0);
}

/// Its leg, let go of, stands where it is under a corner of the machine, its check shut; taken up, the rod line's oil opens it.
#[test]
fn its_leg_stands_on_its_check() {
    let mut b = machine();
    b.tip(Function::Leg, 1.0);
    b.run(1.7);
    b.tip(Function::Leg, 0.0);
    b.run(2.0);
    let stood = b.reading();
    b.run(30.0);
    let later = b.reading();
    println!("{stood:.3?}\n{later:.3?}");
    assert!(stood.rams[3].0 > 0.305 && later.holds[1] > 30.0 && later.valves[1] == 0.0);
    assert!((later.rams[3].0 - stood.rams[3].0).abs() < 2e-3);
    b.tip(Function::Leg, -1.0);
    b.run(3.0);
    assert!(b.reading().rams[3].0 < 0.25, "{:?}", b.reading());
}

/// The lift's hose bursts under a raised load: the load stops within some centimetres. With the lever left up the pump puts the tank on the
/// ground, and when its suction draws air the oil goes milky and the pump gives next to nothing.
#[test]
fn a_burst_hose_drops_nothing_and_empties_the_tank() {
    let mut b = machine();
    b.tip(Function::Lift, 1.0);
    b.run(4.0);
    b.tip(Function::Lift, 0.0);
    b.run(1.0);
    let up = b.reading().rams[1].0;
    assert!(b.burst());
    b.run(2.0);
    let r = b.reading();
    println!("burst: from {up:.3} m {r:.3?}");
    assert!(r.valves[0] < 0.01 && up - r.rams[1].0 < 0.06 && r.rams[1].1.abs() < 1e-3);
    b.tip(Function::Lift, 1.0);
    b.run(60.0);
    let r = b.reading();
    println!("left up: {r:.3?}");
    assert!(r.tank.0 < 15.0 && r.tank.1 > 0.05 && r.pump.0 < 60.0);
}

/// Let down to 1,200 r/min, the breaker works at its maker's pressure and rate, and breaks the slab's edge off in pieces. At full speed the
/// pump gives more than it takes and the rest goes over the relief valve.
#[test]
fn its_breaker_breaks_a_slab() {
    let mut b = machine();
    b.throttle(false);
    b.tip(Function::Breaker, 1.0);
    let mut rates = Vec::new();
    for _ in 0..240 * 30 {
        b.step();
        rates.extend(Some(b.reading().breaker.1).filter(|r| *r > 0.0));
    }
    rates.sort_by(f64::total_cmp);
    let rate = rates[rates.len() / 2];
    let r = b.reading();
    println!("{r:.2?}, {rate:.1} blows a second at work");
    assert!((14.0..24.0).contains(&rate) && r.slab.1 > 20.0 && r.settled);
}

/// Its breaker pulled off at work: the machine's hose keeps the pump's pressure behind its spool, and nobody pushes the halves together. The
/// lever tipped back lets it down to the tank, and they go.
#[test]
fn a_coupling_under_pressure_does_not_go_together() {
    let mut b = machine();
    b.tip(Function::Breaker, 1.0);
    b.run(1.0);
    assert!(!b.couple(), "it comes apart");
    b.run(1.0);
    b.tip(Function::Breaker, 0.0);
    b.run(5.0);
    let held = b.reading();
    println!("{held:.2?}");
    assert!(held.coupling.1 > 2_000.0 && held.breaker.1 == 0.0 && !b.couple());
    b.tip(Function::Breaker, -1.0);
    b.run(1.0);
    b.tip(Function::Breaker, 0.0);
    b.run(1.0);
    println!("{:.2?}", b.reading());
    assert!(b.couple());
    b.tip(Function::Breaker, 1.0);
    b.run(3.0);
    assert!(b.reading().coupling.0 && b.reading().slab.1 > 0.0 && b.reading().settled, "{:.2?}", b.reading());
}
