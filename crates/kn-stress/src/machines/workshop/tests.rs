//! The workshop motor: it starts and runs, hums without its capacitor, and its protector is what stands between a fault and a burnt
//! winding.

use super::{Insulation, Switch, Workshop};

fn on() -> Workshop {
    let mut w = Workshop::new();
    w.key();
    w
}

/// It starts the compressor in under two seconds, its starting winding dropping out on the way, and runs at 3 % slip or less, drawing some 12 A;
/// an hour of it leaves its winding within class B's rise.
#[test]
fn it_starts_and_runs_its_compressor() {
    let mut w = on();
    w.step();
    assert!(w.reading().starting && w.reading().amps > 40.0, "{:?}", w.reading());
    w.run(2.0);
    let r = w.reading();
    println!("{r:?}");
    assert!(!r.starting && (1_440.0..1_490.0).contains(&r.rpm) && (10.0..14.0).contains(&r.amps), "{r:?}");
    w.run(3_600.0);
    let r = w.reading();
    println!("after an hour {:.0} °C", r.winding);
    assert!(!r.cut && (60.0..110.0).contains(&r.winding) && r.insulation == Insulation::Normal, "{r:?}");
}

/// Its capacitor dried out it stands and hums until its protector cuts it out, and tries again when it has cooled; pushed backwards it runs
/// backwards.
#[test]
fn without_its_capacitor_it_hums_and_is_cut_out() {
    let mut w = on();
    w.dry();
    w.run(1.0);
    assert!(w.reading().rpm == 0.0 && w.reading().amps > 45.0, "{:?}", w.reading());
    let mut cuts = 0;
    let mut was = false;
    while cuts < 2 && w.reading().time < 1_800.0 {
        w.step();
        if w.reading().cut && !was {
            cuts += 1;
            println!("cut out after {:.0} s", w.reading().time);
        }
        was = w.reading().cut;
    }
    assert!(cuts == 2 && w.reading().insulation < Insulation::Failed, "{:?}", w.reading());
    let mut w = on();
    w.dry();
    w.push(false);
    w.push(false);
    w.push(false);
    w.run(10.0);
    assert!(w.reading().rpm < -1_400.0, "{:?}", w.reading());
}

/// Its switch welded shut it runs, on three times the current; without its protector that burns it out in minutes, and it is dead.
#[test]
fn a_welded_switch_burns_it_out() {
    let mut w = on();
    w.spoil_switch();
    assert_eq!(w.reading().switch, Switch::Welded);
    w.protect();
    w.run(5.0);
    let r = w.reading();
    assert!(r.starting && r.amps > 30.0 && r.rpm > 1_400.0, "{r:?}");
    while w.reading().insulation != Insulation::Failed && w.reading().time < 1_800.0 {
        w.step();
    }
    println!("burnt out after {:.0} s", w.reading().time);
    assert!(w.reading().time < 600.0, "{:?}", w.reading());
    w.run(30.0);
    assert!(w.reading().amps < 1e-6 && w.reading().rpm.abs() < 1.0, "{:?}", w.reading());
}

/// On a 50 m drum paid out it runs as it should, a few volts down. Left wound, the same motor takes the drum past where PVC softens and its cut-out opens within the hour, which stops the motor; paid out again it is cold and the
/// motor runs on.
#[test]
fn a_wound_extension_drum_cooks_and_cuts_it_out() {
    let mut w = on();
    w.run(10.0);
    let bare = w.reading().rpm;
    // Paid out in full.
    (0..3).for_each(|_| w.plug());
    assert_eq!(w.reading().paid, Some(50.0));
    w.run(600.0);
    let out = w.reading();
    println!("paid out: {:.0} rev/min, drum {:.0} C, {:.1} V down", out.rpm, out.drum.0, out.drum.1);
    assert!(out.rpm > bare - 40.0 && out.drum.0 < 60.0 && (3.0..25.0).contains(&out.drum.1));
    // Wound on the drum.
    w.plug();
    w.plug();
    assert_eq!(w.reading().paid, Some(0.0));
    while !w.reading().drum.2 && w.reading().time < 4_000.0 {
        w.step();
    }
    let hot = w.reading();
    println!("wound: cut out after {:.0} s at {:.0} C", hot.time, hot.drum.0);
    assert!(hot.drum.2 && hot.drum.0 > 100.0);
    w.run(5.0);
    assert!(w.reading().amps < 1e-6 && w.reading().rpm < 0.5 * bare, "{:?}", w.reading());
    // Paid out again, from a cold drum.
    w.plug();
    w.plug();
    w.plug();
    w.plug();
    w.run(60.0);
    let again = w.reading();
    println!("paid out again: {:.0} rev/min, drum {:.0} C", again.rpm, again.drum.0);
    assert!(again.rpm > bare - 40.0 && !again.drum.2);
}

/// Its tap shut it fills its tank to 8 bar, stops, and blows its head pipe off within a few seconds; opened again the tank falls to 6 and it starts,
/// against nothing. With the unloading valve stuck the pipe stays full: from the wall the motor just gets over
/// it, and on a long lead, with less voltage, it hums against it until its protector has it.
#[test]
fn its_compressor_fills_a_tank_and_starts_unloaded() {
    let mut w = on();
    w.draw(false);
    let fills = |w: &mut Workshop| {
        let from = w.reading().time;
        while w.reading().air.calls && w.reading().time < from + 600.0 {
            w.step();
        }
        w.reading().time - from
    };
    let took = fills(&mut w);
    let r = w.reading().air;
    println!("5 to 8 bar in {took:.0} s; {r:.2?}");
    // 24 L up by 3 bar is 71 L of free air, at some 160 L/min 27 s, less what it had pumped before its tap was shut.
    assert!(!r.calls && (r.bar[0] - 8.0).abs() < 0.1 && (15.0..40.0).contains(&took), "{r:?}");
    assert!(r.bar[1] > 7.0);
    w.run(5.0);
    let r = w.reading();
    println!("five seconds on: {:.2} bar in its pipe, {:.0} rpm", r.air.bar[1], r.rpm);
    assert!(r.air.bar[1] < 0.5 && (r.air.bar[0] - 8.0).abs() < 0.2);
    w.draw(true);
    while !w.reading().air.calls && w.reading().time < 200.0 {
        w.step();
    }
    w.run(3.0);
    assert!(w.reading().rpm > 1_400.0 && w.reading().air.bar[0] > 5.5, "{:?}", w.reading());
    // The same with its unloading valve stuck.
    w.stick();
    w.draw(false);
    fills(&mut w);
    w.run(20.0);
    assert!(w.reading().air.bar[1] > 7.0, "{:?}", w.reading().air);
    // On its 50 m lead, all of it paid out.
    (0..3).for_each(|_| w.plug());
    w.draw(true);
    while !w.reading().air.calls && w.reading().time < 400.0 {
        w.step();
    }
    w.draw(false);
    w.run(3.0);
    let r = w.reading();
    println!("against a full pipe: {:.0} rpm, {:.0} A", r.rpm, r.amps);
    assert!(r.rpm.abs() < 300.0 && r.amps > 30.0, "{r:?}");
    while !w.reading().cut && w.reading().time < 900.0 {
        w.step();
    }
    assert!(w.reading().cut);
}

/// With a run capacitor it turns its compressor on less current, at a better power factor, and an hour on its winding is cooler.
#[test]
fn a_run_capacitor_spares_it() {
    let hour = |fitted: bool| {
        let mut w = on();
        if fitted {
            w.fit_run();
        }
        w.run(3_600.0);
        let r = w.reading();
        println!("run capacitor {fitted}: {r:?}");
        (r.amps, r.power / (230.0 * r.amps), r.winding, r.rpm)
    };
    let (plain, run) = (hour(false), hour(true));
    assert!(run.0 < 0.8 * plain.0 && run.1 > plain.1 + 0.1 && run.2 < plain.2 - 10.0 && run.3 > plain.3);
}
