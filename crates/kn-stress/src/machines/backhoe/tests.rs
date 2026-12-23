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

/// The payload weigher reads what is in the loader's bucket off the lift's pressure as the arms rise through the band
/// it is set up for: empty, and loads up to two tonnes, each within 10 kg. Nothing is weighed until the arms have been
/// all the way through the band.
#[test]
fn the_weigher_reads_what_is_in_the_loaders_bucket() {
    for load in [0.0, 600.0, 2_000.0] {
        let mut b = machine();
        b.fill(load);
        b.tip(Function::Lift, 1.0);
        b.run(1.2);
        let early = b.reading();
        b.run(2.8);
        let r = b.reading();
        println!("{load} kg: at {:.3} m, {:.3} m/s, weighed {:?}", r.rams[1].0, r.rams[1].1, r.bucket);
        assert!(early.bucket.1.is_none(), "{load} kg was weighed before the arms had been through the band");
        let Some(read) = r.bucket.1 else { panic!("{load} kg was not weighed at all") };
        assert!((read - load).abs() < 10.0, "{load} kg read as {read:.0} kg");
    }
}

/// Lifted at any other speed, the weigher has nothing to go on: at nine tenths of the lever the arms rise at three
/// quarters of the speed it was set up for, and it says nothing until the lever is taken all the way.
#[test]
fn it_weighs_nothing_when_the_arms_rise_at_another_speed() {
    let mut b = machine();
    b.fill(900.0);
    b.tip(Function::Lift, 0.9);
    b.run(4.0);
    let slow = b.reading();
    println!("slow: at {:.3} m, {:.3} m/s, weighed {:?}", slow.rams[1].0, slow.rams[1].1, slow.bucket);
    assert!(slow.rams[1].1 > 0.1 && slow.rams[1].1 < 0.14, "the arms rose at {:.3} m/s", slow.rams[1].1);
    assert!(slow.bucket.1.is_none(), "it weighed a lift off its speed as {:?} kg", slow.bucket.1);
    let mut again = machine();
    again.fill(900.0);
    again.tip(Function::Lift, 1.0);
    again.run(4.0);
    let Some(read) = again.reading().bucket.1 else { panic!("it weighed nothing at the lever it is set up for") };
    assert!((read - 900.0).abs() < 10.0, "it read {read:.0} kg of 900");
}

/// The fuel system under load: the hand throttle wide, the lift held against its stop so the pump sits on its relief.
fn worked(set: &dyn Fn(&mut Backhoe)) -> super::BackhoeReading {
    let mut b = machine();
    for _ in 0..2 {
        b.throttle(true);
    }
    set(&mut b);
    b.tip(Function::Lift, 1.0);
    b.run(12.0);
    b.reading()
}

/// The fuel reaches the engine through a strainer, a lift pump on the crank and a filter into the rail. Clean and full,
/// with the throttle wide and the lift on its stop, the rail stands at its 1,200 bar setting and the engine has all it
/// asks for.
#[test]
fn a_clean_fuel_system_fills_its_rail_and_feeds_the_engine() {
    let r = worked(&|_| ());
    println!("clean: {:?} at {:.0} rpm, {:.0} N·m", r.fuel, r.engine.0, r.engine.1);
    assert!(r.fuel.1 > 0.99, "only {:.3} of the fuel asked for reached it", r.fuel.1);
    assert!((r.fuel.2 - 1_200.0).abs() < 12.0, "the rail stood at {:.0} bar", r.fuel.2);
    assert!(r.engine.0 > 2_100.0 && r.engine.1 > 200.0, "it ran at {:.0} rpm, {:.0} N·m", r.engine.0, r.engine.1);
    assert!(r.fuel.0 > 129.0, "{:.1} L left in the tank", r.fuel.0);
}

/// A fuel filter holds up nothing until it is nearly shut: half and four fifths clogged it feeds the engine as before,
/// nineteen twentieths costs it a third of its fuel and much of its speed, and at that point the rail cannot be
/// held at its setting.
#[test]
fn a_filter_holds_up_nothing_until_it_is_nearly_shut() {
    let (half, most) = (worked(&|b| b.clog(0.5)), worked(&|b| b.clog(0.8)));
    assert!(half.fuel.1 > 0.99 && most.fuel.1 > 0.99, "{:.3} and {:.3} of its fuel", half.fuel.1, most.fuel.1);
    let nearly = worked(&|b| b.clog(0.95));
    println!("0.95 clogged: {:?} at {:.0} rpm", nearly.fuel, nearly.engine.0);
    assert!(nearly.fuel.1 > 0.4 && nearly.fuel.1 < 0.8, "{:.3} of its fuel reached it", nearly.fuel.1);
    assert!(nearly.fuel.2 < 700.0, "the rail still stood at {:.0} bar", nearly.fuel.2);
    assert!(nearly.engine.0 > 600.0 && nearly.engine.0 < 1_600.0, "it ran at {:.0} rpm", nearly.engine.0);
}

/// Three ways to stop it dead at work: the tank run dry, so the pick-up draws air; a cold morning on summer diesel,
/// whose wax plugs the filter (EN 116 puts its cloud at −5 °C); and a dead lift pump, which leaves the injection pump
/// nothing to fill the rail with.
#[test]
fn an_empty_tank_a_cold_morning_or_a_dead_lift_pump_stops_it() {
    let dry = worked(&|b| b.refuel(0.0));
    println!("dry: {:?} at {:.0} rpm", dry.fuel, dry.engine.0);
    assert!(dry.fuel.0 < 0.1, "{:.2} L left in the tank", dry.fuel.0);
    let cold = worked(&|b| {
        b.morning(true);
    });
    let dead = worked(&|b| b.lift_pump(false));
    for (name, r) in [("dry", dry), ("cold", cold), ("dead pump", dead)] {
        assert!(r.fuel.1 < 0.01, "{name}: {:.3} of its fuel still reached it", r.fuel.1);
        assert!(r.engine.0 < 100.0, "{name}: it still ran at {:.0} rpm", r.engine.0);
        assert!(r.fuel.2 < 300.0, "{name}: its rail still stood at {:.0} bar", r.fuel.2);
    }
}

/// Its cooling at work, four minutes on the relief with the throttle wide: clean, the thermostat holds the block
/// under 95 °C and the viscous fan idles. Without the belt that turns pump and fan, with the thermostat stuck shut, or
/// with its core packed, the block goes over 100 °C, and a packed core makes the viscous clutch grip and the fan run
/// faster for nothing.
#[test]
fn its_cooling_holds_the_block_unless_the_belt_the_thermostat_or_the_core_lets_it_down() {
    let long = |set: &dyn Fn(&mut Backhoe)| {
        let mut b = machine();
        for _ in 0..2 {
            b.throttle(true);
        }
        set(&mut b);
        b.tip(Function::Lift, 1.0);
        b.run(240.0);
        b.reading()
    };
    let clean = long(&|_| ());
    println!("clean: block {:.0} C, water {:.0} C, fan {:.0} rpm", clean.water.0, clean.water.1, clean.water.2);
    assert!(clean.water.0 < 95.0, "clean, its block stood at {:.0} °C", clean.water.0);
    assert!(clean.water.1 < 90.0 && clean.water.1 > 70.0, "its water stood at {:.0} °C", clean.water.1);
    assert!(clean.water.2 > 500.0, "its fan turned at {:.0} r/min", clean.water.2);
    let gone = long(&|b| b.fan_belt(false));
    assert!(gone.water.2 < 1.0, "with no belt the fan still turned at {:.0} r/min", gone.water.2);
    assert!(gone.water.0 > 105.0, "with no belt its block stood at {:.0} °C", gone.water.0);
    let stuck = long(&|b| b.thermostat(Some(0.0)));
    assert!(stuck.water.0 > 105.0, "with its thermostat shut its block stood at {:.0} °C", stuck.water.0);
    let packed = long(&|b| b.cover(0.95));
    println!("packed: block {:.0} C, fan {:.0} rpm", packed.water.0, packed.water.2);
    assert!(packed.water.0 > 95.0, "with its core packed its block stood at {:.0} °C", packed.water.0);
    assert!(packed.water.2 > clean.water.2 + 200.0, "its fan turned at {:.0} r/min", packed.water.2);
}

/// Its oil: a gear pump on the crank through the filter to the gallery, laid to its engine's own pump law. Working
/// warm at its top speed, the gallery stands just under the pump's 5 bar relief; the oil filter all but shut drops it
/// under 2 bar, and a cut line drops it and empties the sump as it runs.
#[test]
fn a_clogged_oil_filter_or_a_cut_line_drops_its_gallery() {
    let clean = worked(&|_| ());
    println!("clean: {:.2} bar, {:.1} L", clean.oil.0, clean.oil.1);
    assert!(clean.oil.0 > 3.5 && clean.oil.0 < 5.0, "its gallery stood at {:.2} bar", clean.oil.0);
    assert!(clean.oil.1 > 13.5, "{:.1} L of oil left in the sump", clean.oil.1);
    let clogged = worked(&|b| b.oil_filter(0.98));
    println!("clogged: {:.2} bar", clogged.oil.0);
    assert!(clogged.oil.0 < 2.0, "with its filter all but shut the gallery stood at {:.2} bar", clogged.oil.0);
    assert!((clogged.oil.2 - 0.98).abs() < 1e-9, "the filter read {:.2} clogged", clogged.oil.2);
    let cut = worked(&|b| b.oil_line(2e-5));
    println!("cut: {:.2} bar, {:.1} L", cut.oil.0, cut.oil.1);
    assert!(cut.oil.0 < 3.0, "with a cut line the gallery stood at {:.2} bar", cut.oil.0);
    assert!(cut.oil.1 < 12.0, "with a cut line {:.1} L was still in the sump", cut.oil.1);
}
