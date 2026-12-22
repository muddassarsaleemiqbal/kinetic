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
