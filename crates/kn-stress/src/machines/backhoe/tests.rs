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
/// nineteen twentieths costs it a third of its fuel and much of its speed, and at that point the rail cannot be held
/// at its setting; all but shut, it stalls.
#[test]
fn a_filter_holds_up_nothing_until_it_is_nearly_shut() {
    let (half, most) = (worked(&|b| b.clog(0.5)), worked(&|b| b.clog(0.8)));
    assert!(half.fuel.1 > 0.99 && most.fuel.1 > 0.99, "{:.3} and {:.3} of its fuel", half.fuel.1, most.fuel.1);
    let nearly = worked(&|b| b.clog(0.94));
    println!("0.94 clogged: {:?} at {:.0} rpm", nearly.fuel, nearly.engine.0);
    assert!(nearly.fuel.1 > 0.4 && nearly.fuel.1 < 0.85, "{:.3} of its fuel reached it", nearly.fuel.1);
    assert!(nearly.fuel.2 < 900.0, "the rail still stood at {:.0} bar", nearly.fuel.2);
    assert!(nearly.engine.0 > 700.0 && nearly.engine.0 < 1_800.0, "it ran at {:.0} rpm", nearly.engine.0);
    let shut = worked(&|b| b.clog(0.97));
    assert!(shut.engine.0 < 100.0, "all but shut, it ran on at {:.0} rpm", shut.engine.0);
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

/// Its fuel tank breathes through its cap: a valve lets air in as the engine draws. With the cap's valves blocked,
/// what the engine draws leaves a vacuum over the rest of the fuel, and in ten minutes of work that vacuum is deep
/// enough to stop it. With the cap clear, the tank sits at the little vacuum its inlet valve cracks at.
#[test]
fn a_blocked_cap_pulls_a_vacuum_over_the_fuel_and_stops_it() {
    let long = |set: &dyn Fn(&mut Backhoe), seconds: f64| {
        let mut b = machine();
        for _ in 0..2 {
            b.throttle(true);
        }
        set(&mut b);
        b.tip(Function::Lift, 1.0);
        b.run(seconds);
        b.reading()
    };
    let shut = long(&|b| b.cap(true), 600.0);
    println!("blocked: {:+.0} mbar, {:.2} of its fuel, {:.0} rpm", shut.fuel_tank.0, shut.fuel.1, shut.engine.0);
    assert!(shut.fuel_tank.2, "its cap did not read as blocked");
    assert!(shut.fuel_tank.0 < -250.0, "the tank stood at {:+.0} mbar", shut.fuel_tank.0);
    assert!(shut.fuel.1 < 0.01 && shut.engine.0 < 100.0, "it ran on at {:.0} rpm", shut.engine.0);
    let clear = long(&|_| (), 60.0);
    assert!(clear.fuel_tank.0 > -60.0, "with its cap clear the tank stood at {:+.0} mbar", clear.fuel_tank.0);
    assert!(clear.engine.0 > 2_100.0, "with its cap clear it ran at {:.0} rpm", clear.engine.0);
}

/// A tank is filled through its open neck, so the air that the fuel drives out leaves by it: with 130 L let into the dry tank, or 20 L more
/// poured from a nozzle, under a cap whose valves are blocked, no pressure is shut in. Shut in, the dry tank's air would stand at ten bar.
#[test]
fn filling_a_tank_with_a_blocked_cap_shuts_no_pressure_in() {
    let mut b = machine();
    b.cap(true);
    b.refuel(0.0);
    b.run(1.0);
    b.refuel(110.0);
    b.run(1.0);
    assert!(b.reading().fuel_tank.0.abs() < 5.0, "{:+.0} mbar", b.reading().fuel_tank.0);
    b.fuel_up(true);
    b.run(10.0);
    b.fuel_up(false);
    let r = b.reading();
    println!("{:.1} L in it, {:+.1} mbar", r.fuel.0, r.fuel_tank.0);
    assert!(
        r.fuel.0 > 115.0 && r.fuel_tank.2 && r.fuel_tank.0.abs() < 5.0,
        "{:.1} L, {:+.0} mbar",
        r.fuel.0,
        r.fuel_tank.0
    );
}

/// Water lies under the fuel, where the pick-up finds it. Two litres of it reach the filter within a minute of work
/// and stop the engine; and the pick-up, standing 5 mm off the floor, draws air while a litre is still in the tank.
#[test]
fn water_under_the_fuel_stops_it_and_the_pick_up_leaves_a_litre_behind() {
    let mut wet = machine();
    for _ in 0..2 {
        wet.throttle(true);
    }
    wet.water(2.0);
    wet.tip(Function::Lift, 1.0);
    wet.run(60.0);
    let r = wet.reading();
    println!("wet: {:.0} mL under it, {:.2} of its fuel, {:.0} rpm", r.fuel_tank.1, r.fuel.1, r.engine.0);
    assert!((r.fuel_tank.1 - 2_000.0).abs() < 1.0, "{:.0} mL of water under the fuel", r.fuel_tank.1);
    assert!(r.fuel.1 < 0.2, "{:.2} of its fuel still reached it", r.fuel.1);
    assert!(r.engine.0 < 100.0, "it ran on at {:.0} rpm", r.engine.0);
    let low = worked(&|b| b.refuel(1.0));
    println!("low: {:.1} L left, {:.2} of its fuel, {:.0} rpm", low.fuel.0, low.fuel.1, low.engine.0);
    assert!(low.fuel.0 > 0.9, "only {:.2} L was left in the tank", low.fuel.0);
    assert!(low.fuel.1 < 0.01 && low.engine.0 < 100.0, "it ran on at {:.0} rpm", low.engine.0);
}

/// Its starter: a series motor through a 10.5:1 ring gear off a 12 V battery of 90 Ah. Turning the key on a stopped
/// engine cranks it at a couple of hundred revolutions on two or three hundred amps, with the battery down to about
/// 11 V. At a twelfth of its charge the battery only pulls the bus down and the engine does not turn.
#[test]
fn the_starter_cranks_it_and_a_flat_battery_does_not() {
    let stall = |set: &dyn Fn(&mut Backhoe)| {
        let mut b = machine();
        b.refuel(0.0);
        b.run(14.0);
        b.refuel(130.0);
        set(&mut b);
        b.crank(true);
        b.run(3.0);
        b.reading()
    };
    let cranked = stall(&|_| ());
    println!("cranking: {:.0} rpm, {:.2} V, {:.0} A", cranked.engine.0, cranked.electric.0, cranked.electric.1);
    assert!(cranked.engine.0 > 100.0 && cranked.engine.0 < 400.0, "it cranked at {:.0} rpm", cranked.engine.0);
    assert!(cranked.electric.1 > 150.0 && cranked.electric.1 < 500.0, "it drew {:.0} A", cranked.electric.1);
    assert!(cranked.electric.0 > 9.5 && cranked.electric.0 < 12.0, "the bus stood at {:.2} V", cranked.electric.0);
    let flat = stall(&|b| b.battery(0.08));
    println!("flat: {:.0} rpm, {:.2} V, {:.0} A", flat.engine.0, flat.electric.0, flat.electric.1);
    assert!(flat.engine.0 < 10.0, "on a flat battery it still turned at {:.0} rpm", flat.engine.0);
    assert!(flat.electric.0 < 8.0, "on a flat battery the bus stood at {:.2} V", flat.electric.0);
}

/// Run dry, it cannot simply be refuelled and started: air is locked in the injection pump, and the crank turns the
/// lift pump too slowly to drive it out. Three minutes on the hand primer bleeds it, and then the key starts it.
#[test]
fn after_a_dry_tank_it_starts_again_once_the_air_is_bled() {
    let mut b = machine();
    b.refuel(0.0);
    b.run(14.0);
    assert!(b.reading().engine.0 < 100.0, "it was still running");
    b.refuel(130.0);
    b.crank(true);
    b.run(10.0);
    let unbled = b.reading();
    println!("unbled: {:.0} rpm, {:.2} of its fuel", unbled.engine.0, unbled.fuel.1);
    assert!(unbled.fuel.1 < 0.01, "unbled, {:.2} of its fuel reached it", unbled.fuel.1);
    b.crank(false);
    b.prime(1.0);
    b.run(180.0);
    b.prime(0.0);
    b.crank(true);
    b.run(4.0);
    let started = b.reading();
    println!("started: {:.0} rpm, {:.2} of its fuel, rail {:.0} bar", started.engine.0, started.fuel.1, started.fuel.2);
    assert!(started.engine.0 > 1_500.0, "after bleeding it ran at {:.0} rpm", started.engine.0);
    assert!(started.fuel.1 > 0.9 && started.fuel.2 > 1_000.0, "its rail stood at {:.0} bar", started.fuel.2);
    assert!(started.electric.1 < 1.0, "the starter still drew {:.0} A", started.electric.1);
}

/// Its alternator turns on the fan belt's pulley and holds the bus over the battery's own volts. One diode left open
/// barely moves the bus: what gives it away is the swing in its current, which grows more than tenfold.
#[test]
fn an_open_diode_shows_in_the_alternators_ripple() {
    let sound = worked(&|_| ());
    println!("sound: {:.2} V, ripple {:.2} A", sound.electric.0, sound.electric.3);
    assert!(sound.electric.0 > 12.9, "the bus stood at {:.2} V", sound.electric.0);
    assert!(sound.electric.3 > 1.0 && sound.electric.3 < 30.0, "its ripple was {:.2} A", sound.electric.3);
    let open = worked(&|b| b.diode(true));
    println!("open diode: {:.2} V, ripple {:.2} A", open.electric.0, open.electric.3);
    assert!(open.electric.3 > 10.0 * sound.electric.3, "its ripple was {:.2} A", open.electric.3);
    assert!((open.electric.0 - sound.electric.0).abs() < 0.3, "the bus moved to {:.2} V", open.electric.0);
}

/// What its belt drives, as the bench draws it. Warm and running, the fan turns, and behind its viscous clutch it
/// turns slower than its belt would have it; the alternator turns at its pulley's 2.4 times the crank. The starter
/// stands still, since the engine is running. With the belt off, both stop, and the fan's own drag brings it down.
#[test]
fn its_fan_and_its_alternator_turn_on_their_belt() {
    let mut b = machine();
    for _ in 0..2 {
        b.throttle(true);
    }
    b.run(12.0);
    let omega = b.reading().engine.0 * core::f64::consts::PI / 30.0;
    let [fan, alternator, starter] = b.spins();
    assert!(fan.1 > 20.0, "the fan stands at {:.1} rad/s", fan.1);
    assert!(fan.1 < 1.1 * 1.1 * omega, "the fan outruns its belt at {:.1} rad/s", fan.1);
    assert!((alternator.1 - 2.4 * omega).abs() < 1e-9, "the alternator turns at {:.1} rad/s", alternator.1);
    assert!(starter.1.abs() < 1e-9, "the starter turns at {:.1} rad/s with the engine running", starter.1);
    let turned = fan.0;
    assert!(turned > 0.0, "the fan has not turned");
    b.fan_belt(false);
    b.run(12.0);
    let [stopped, idle, _] = b.spins();
    assert!(stopped.1 < 0.1 * fan.1, "the fan still turns at {:.1} rad/s with its belt off", stopped.1);
    assert!(idle.1.abs() < 1e-9, "the alternator still turns at {:.1} rad/s", idle.1);
    assert!(stopped.0 > turned, "the fan's angle went backwards");
}

/// Filling it from a dispenser's nozzle: the nozzle pours its 60 L/min into the neck, and the neck
/// swallows it without backing up until the tank's own liquid comes up under the foot. It clicks off there with the
/// tank full and nothing spilled, and the engine runs on what went in.
#[test]
fn a_nozzle_fills_its_tank_and_clicks_off() {
    let mut b = machine();
    b.refuel(115.0);
    b.fuel_up(true);
    b.run(1.0);
    let pouring = b.reading().fill.0;
    assert!((pouring - 60.0).abs() < 1.0, "the nozzle pours {pouring:.0} L/min");
    let mut ran = 1.0;
    while ran < 60.0 && !b.reading().fill.1 {
        b.run(5.0);
        ran += 5.0;
    }
    let r = b.reading();
    assert!(r.fill.1, "it never clicked off, after {ran:.0} s");
    assert!(r.fuel.0 > 120.0, "it clicked off with {:.0} L in", r.fuel.0);
    assert!(r.fill.2 < 0.01, "it spilled {:.2} L", r.fill.2);
    // Full, it starts and runs.
    b.fuel_up(false);
    for _ in 0..2 {
        b.throttle(true);
    }
    b.run(10.0);
    assert!(b.reading().engine.0 > 1_000.0, "it runs at {:.0} r/min on a full tank", b.reading().engine.0);
}
