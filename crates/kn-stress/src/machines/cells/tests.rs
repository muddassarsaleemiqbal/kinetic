//! Bench 5's cell lab against ST-03 and ST-04 on the full 96-cell pack, through the network: a weak cell sets the
//! cut-off, balancing narrows a spread, a nailed cell runs away and spreads or is arrested, and the pack's books close.

use kn_couple_machines::Loss;
use kn_storage::pack::{Contactors, Fault};

use super::{CellLab, DT, Duty, EV_AMP_HOURS, SUSPECT};

fn lab() -> CellLab {
    let Some(l) = CellLab::new() else { panic!("pack") };
    l
}

/// ST-03 on the bench: from 50 % at 1 C, the weak cell (15 % less capacity) reaches 2.8 V first and the BMS opens on
/// it. The pack has given about the weak cell's own half, 0.85 × 25 Ah, not a healthy cell's 25 Ah (3 %: it cuts off
/// on its loaded voltage a little before it is empty); a healthy pack from 50 % gives more than the weak one did.
#[test]
fn a_weak_cell_cuts_the_discharge_off() {
    let mut weak = lab();
    weak.weaken();
    weak.run(2.0, DT);
    assert_eq!(weak.bms().0, Contactors::Closed);
    weak.set_duty(Duty::Discharge);
    let mut minutes = 0.0;
    while weak.bms().1.is_none() && minutes < 40.0 {
        weak.run(60.0, 1.0 / 24.0);
        minutes += 1.0;
    }
    let r = weak.reading();
    assert_eq!(weak.bms(), (Contactors::Open, Some(Fault::UnderVoltage(SUSPECT))));
    let want = 0.85 * 0.5 * EV_AMP_HOURS;
    assert!((r.amp_hours - want).abs() / want < 0.03, "{} Ah given, weak cell's {want}", r.amp_hours);
    let mut healthy = lab();
    healthy.run(2.0, DT);
    healthy.set_duty(Duty::Discharge);
    healthy.run(60.0 * minutes, 1.0 / 24.0);
    assert!(healthy.bms().1.is_none(), "healthy pack: {:?}", healthy.bms());
    assert!(healthy.reading().amp_hours > r.amp_hours, "the healthy pack runs on");
    println!("weak cell: cut off after {minutes} min, {:.2} Ah ({want:.2}), pack {:.1} V", r.amp_hours, r.volts);
}

/// ST-03's balancing on the bench: the suspect cell left 3 % fuller than the rest stands more than 10 mV above them;
/// resting with the contactors closed it bleeds through its 33 Ω until it is within the BMS's 5 mV window, and so
/// under ST-03's 10 mV, over hours of bench time at a one-second step.
#[test]
fn balancing_narrows_a_spread() {
    let mut l = lab();
    let spec = l.pack.spec().clone();
    for (k, c) in l.pack.cells_mut().iter_mut().enumerate() {
        c.set_state_of_charge(&spec, if k == SUSPECT { 0.93 } else { 0.9 });
    }
    l.run(10.0, DT);
    let before = l.reading();
    assert!(before.cells.1 - before.cells.0 > 0.01 && before.bleeding == 1, "{before:?}");
    let mut hours = 0;
    while l.reading().bleeding > 0 && hours < 24 {
        l.run(3600.0, 1.0);
        hours += 1;
    }
    let after = l.reading();
    let spread = after.cells.1 - after.cells.0;
    assert!(after.bleeding == 0 && spread < 0.01, "after {hours} h: {spread} V, {} bleeding", after.bleeding);
    println!("balancing: {:.1} mV to {:.1} mV in {hours} h", 1e3 * (before.cells.1 - before.cells.0), 1e3 * spread);
}

/// Nails the suspect cell (5 mΩ) of a resting pack, charged full or half, with or without fire barriers and its coolant pump, for an hour
/// at a tenth-second step: the hottest temperature, °C, the cells run away and the BMS's fault.
fn nailed(full: bool, barrier: bool, pump: bool) -> (f64, usize, Option<Fault>) {
    let mut l = lab();
    if full {
        let spec = l.pack.spec().clone();
        for c in l.pack.cells_mut() {
            c.set_state_of_charge(&spec, 1.0);
        }
    }
    l.set_barrier(barrier);
    l.set_pump(pump);
    l.run(1.0, DT);
    l.nail();
    let mut hottest = 0.0_f64;
    for _ in 0..3600 {
        l.run(1.0, 0.1);
        hottest = hottest.max(l.reading().hottest.0);
    }
    (hottest, l.reading().runaway, l.bms().1)
}

/// ST-04 on the bench: charged full and nailed, the suspect cell passes 150 °C and runs away; the BMS opens on its temperature. With
/// the coolant pump stopped, along the bare row (3 W/K between cells) its neighbours follow it and theirs after them;
/// fire barriers (0.2 W/K) arrest it at the one cell. With the pump running, the cold plate alone holds the bare row's
/// neighbours below their onset, and half charged a cell has too little in it to set the next one off.
#[test]
fn a_nailed_cell_spreads_along_a_bare_row_and_barriers_arrest_it() {
    let (bare, spread, fault) = nailed(true, false, false);
    let (fenced, alone, fenced_fault) = nailed(true, true, false);
    let (pumped, held, pumped_fault) = nailed(true, false, true);
    let (_, half, _) = nailed(false, false, false);
    println!(
        "nail, pump stopped: bare row {bare:.0} °C, {spread} cells ran away; with barriers {fenced:.0} °C, {alone}; \
         pump running, bare row {pumped:.0} °C, {held}; half charged, bare, {half}"
    );
    assert!(bare > 150.0 && spread >= 3, "bare: {bare} °C, {spread} ran away");
    assert!(fenced > 150.0 && alone == 1, "barriers: {fenced} °C, {alone} ran away");
    assert!(pumped > 150.0 && held == 1, "pumped: {pumped} °C, {held} ran away");
    assert!(half == 1, "half charged: {half} ran away");
    for f in [fault, fenced_fault, pumped_fault] {
        assert!(matches!(f, Some(Fault::OverTemperature(_))), "{f:?}");
    }
}

/// The pack's books close on the bench: a minute each discharging, charging and resting with a weak cell, the
/// pack's balance against the network's terminal leaves nothing unaccounted (1e-9 of the power through it, the
/// engine meter's 1 % being far looser), the charge's cell heat and side reactions on the losses.
#[test]
fn the_books_close_on_the_bench() {
    let mut l = lab();
    l.weaken();
    l.run(2.0, DT);
    for duty in [Duty::Discharge, Duty::Charge, Duty::Rest] {
        l.set_duty(duty);
        l.run(60.0, DT);
        let b = l.balance();
        let through = b.input.value().max(b.output.value()).max(1.0);
        assert!(b.unaccounted().value().abs() <= 1e-9 * through, "{}: {b:?}", duty.name());
        assert!(b.loss(Loss::Cell).value() > 0.0, "{}: no cell heat", duty.name());
        println!(
            "{}: in {:.1} W, out {:.1} W, cell heat {:.2} W, stored {:.1} W, unaccounted {:.1e} W",
            duty.name(),
            b.input.value(),
            b.output.value(),
            b.loss(Loss::Cell).value(),
            b.stored.value(),
            b.unaccounted().value()
        );
    }
}

/// Plugged into a motorway's fast charger at a tenth full, the pack takes 3 C once its insulation is tried and its side
/// brought up: seven tenths of 50 Ah at 150 A is 14 min, and it is there within 16, no cell past its limit. Then the
/// current falls away as its cells come to the voltage asked, and unplugged, the contactors open on no current.
#[test]
fn a_fast_charge_fills_to_four_fifths_and_tapers() {
    let mut l = lab();
    let spec = l.pack.spec().clone();
    for c in l.pack.cells_mut() {
        c.set_state_of_charge(&spec, 0.1);
    }
    l.run(2.0, DT);
    l.set_duty(Duty::Fast);
    l.run(5.0, DT);
    assert!(l.reading().amps.abs() < 0.1, "{} A while it tries the insulation", l.reading().amps);
    let mut minutes = 0.0;
    while l.reading().charge.0 < 0.8 && minutes < 30.0 {
        l.run(15.0, 1.0 / 24.0);
        minutes += 0.25;
    }
    let r = l.reading();
    assert!((13.5..16.0).contains(&minutes) && l.bms().1.is_none(), "{minutes} min, {:?} {r:?}", l.bms());
    l.run(900.0, 1.0 / 24.0);
    let late = l.reading();
    assert!(late.amps > -30.0 && late.charge.0 > 0.95 && late.cells.1 < 4.2, "{late:?}");
    let drawn = l.fast().unwrap().draws().value();
    assert!(drawn > -late.volts * late.amps);
    l.set_duty(Duty::Rest);
    l.run(3.0, DT);
    let gone = l.fast().unwrap();
    assert!(!gone.closes() && gone.gives().0.value() < 60.0 && l.reading().amps.abs() < 0.1);
}
