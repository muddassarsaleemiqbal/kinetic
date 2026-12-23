//! ST-03 and ST-04: a lithium-ion pack's weak cell, BMS cut-off, balancing and cold-charge lockout; a nailed cell's

#![expect(clippy::as_conversions, reason = "test arithmetic on cell indices")]
//! runaway, its spread to a neighbour, and its arrest by a fire barrier.

use kn_units::{Amps, JoulesPerKelvin, Kelvin, Ohms, Seconds, Volts, WattsPerKelvin};

use super::{Bms, Contactors, Fault, Fuse, Pack, Thermal};
use crate::cell::{Cell, Chemistry};
use crate::lithium::{cell, reactions};

/// A row of 5 Ah NMC cells, each about 90 g (90 J/K), on a cold plate at 25 °C: 1 W/K between neighbours (no barrier)
/// and 0.5 W/K to the plate (estimates of a module's).
fn thermal(adjacent: f64) -> Thermal {
    Thermal {
        heat_capacity: JoulesPerKelvin::new(90.0),
        adjacent: WattsPerKelvin::new(adjacent),
        cooling: WattsPerKelvin::new(0.5),
        coolant: Kelvin::from_celsius(25.0).unwrap(),
    }
}

/// The design's NMC BMS: the cell window 2.8–4.2 V, 50 A, 60 °C, no charge below 0 °C.
fn bms() -> Bms {
    Bms::new((2.8, 4.2), 50.0, 273.15 + 60.0, 273.15)
}

/// A pack with its contactors closed through pre-charge.
fn closed(count: usize) -> Pack {
    let mut pack = Pack::new(cell(Chemistry::Nmc, 5.0), count, thermal(1.0)).with_bms(bms());
    pack.bms_mut().unwrap().close();
    pack.advance(Amps::ZERO, Seconds::new(1.0));
    assert_eq!(pack.bms().unwrap().contactors(), Contactors::Closed);
    pack
}

/// ST-03 (`machines-storage.md` §6.2; Plett 2015, vol. 2): twelve cells, the sixth with 15 % less capacity, at 1C. The
/// BMS cuts off when the weak cell reaches 2.8 V, while the others still hold some 15 % of their charge; the pack
/// delivers what that cell alone delivers to 2.8 V at the same current (by hand, run on its own: within 1 %).
#[test]
fn st03_a_weak_cell_sets_the_cut_off() {
    let mut pack = closed(12);
    pack.cells_mut()[5].set_spread(0.85, 1.0);
    let dt = Seconds::new(1.0);
    let mut ah = 0.0;
    while pack.bms().unwrap().contactors() == Contactors::Closed && ah < 6.0 {
        pack.advance(Amps::new(5.0), dt);
        ah += 5.0 / 3600.0;
    }
    ah -= 5.0 / 3600.0;
    assert_eq!(pack.bms().unwrap().fault(), Some(Fault::UnderVoltage(5)));
    let others = pack.cells().iter().enumerate().filter(|(k, _)| *k != 5);
    assert!(others.clone().all(|(_, c)| c.state_of_charge() > 0.12), "the strong cells keep their charge");
    let spec = cell(Chemistry::Nmc, 5.0);
    let mut alone = Cell::new(&spec, 298.15);
    alone.set_spread(0.85, 1.0);
    let mut want: f64 = 0.0;
    while alone.advance(&spec, 5.0, 1.0).terminal >= 2.8 && want < 6.0 {
        want += 5.0 / 3600.0;
    }
    assert!((ah - want).abs() / want < 0.01, "pack {ah} Ah, the weak cell alone {want} Ah");
    assert_eq!(pack.advance(Amps::new(5.0), dt).value(), pack.volts().iter().sum::<f64>(), "open, nothing flows");
}

/// ST-03's balancing: eight cells left at 95 % to 98.5 % charge stand some 40 mV apart; resting with the contactors
/// closed, the bleed resistors (33 Ω) bring them within 10 mV.
#[test]
fn st03_balancing_narrows_the_spread() {
    let mut pack = closed(8);
    let spec = pack.spec().clone();
    for (k, c) in pack.cells_mut().iter_mut().enumerate() {
        c.set_state_of_charge(&spec, 0.95 + 0.005 * k as f64);
    }
    pack.advance(Amps::ZERO, Seconds::new(1.0));
    let spread = |p: &Pack| {
        let v = p.volts();
        v.iter().copied().fold(f64::MIN, f64::max) - v.iter().copied().fold(f64::MAX, f64::min)
    };
    assert!(spread(&pack) > 0.03, "{}", spread(&pack));
    for _ in 0..(6 * 3600) {
        pack.advance(Amps::ZERO, Seconds::new(1.0));
    }
    assert!(spread(&pack) < 0.010, "after balancing {} V", spread(&pack));
}

/// A pack left on a network rests with a current of the solve's rounding, not zero: it balances all the same, and
/// stops at a real discharge.
#[test]
fn a_rounding_current_still_balances() {
    let mut pack = closed(2);
    let spec = pack.spec().clone();
    pack.cells_mut()[0].set_state_of_charge(&spec, 0.9);
    pack.cells_mut()[1].set_state_of_charge(&spec, 0.98);
    pack.advance(Amps::new(1e-9), Seconds::new(1.0));
    assert_eq!(pack.bleeding(), &[false, true]);
    pack.advance(Amps::new(super::RESTING * 2.0), Seconds::new(1.0));
    assert_eq!(pack.bleeding(), &[false, false]);
}

/// ST-03's cold-charge lockout: at −5 °C the BMS allows no charge current, and a charge pushed in anyway opens it.
#[test]
fn st03_no_charge_below_freezing() {
    let mut pack = closed(4);
    let spec = pack.spec().clone();
    for c in pack.cells_mut() {
        c.set_state_of_charge(&spec, 0.5);
    }
    pack.set_temperature(273.15 - 5.0);
    pack.thermal_mut().coolant = Kelvin::from_celsius(-5.0).unwrap();
    let (discharge, charge) = pack.limits().unwrap();
    assert!(discharge.value() > 0.0 && charge.value() == 0.0);
    pack.advance(Amps::new(-2.0), Seconds::new(1.0));
    assert_eq!(pack.bms().unwrap().fault(), Some(Fault::ColdCharge));
    assert!(pack.companion(Seconds::new(1.0)).is_none());
}

/// Ageing inside a pack: ten minutes' charge at 1 C at −10 °C with no BMS to stop it plates 10 % of the 0.833 Ah
/// pushed in (the limit is zero there), so every cell loses 1.67 % of its capacity to plating (to within the one ageing
/// period still gathering), a little more to cycling, and its resistance grows twice its fade.
#[test]
fn a_cold_fast_charge_ages_the_cells() {
    let mut pack = Pack::new(cell(Chemistry::Nmc, 5.0), 4, thermal(1.0));
    let spec = pack.spec().clone();
    for c in pack.cells_mut() {
        c.set_state_of_charge(&spec, 0.3);
    }
    pack.set_temperature(263.15);
    pack.thermal_mut().coolant = Kelvin::from_celsius(-10.0).unwrap();
    pack.thermal_mut().cooling = WattsPerKelvin::new(1.0e6);
    for _ in 0..(600 * 240) {
        pack.advance(Amps::new(-5.0), Seconds::new(1.0 / 240.0));
    }
    let want = 0.1 * (5.0 * 600.0 / 3600.0) / 5.0;
    for (c, a) in pack.cells().iter().zip(pack.aged().0) {
        let (fade, growth) = c.ageing();
        assert!((a.parts().2 - want).abs() < want / 600.0, "plated {} vs {want}", a.parts().2);
        let (calendar, cycle, plated) = a.parts();
        assert!((fade - calendar - cycle - plated).abs() < 1e-15 && (growth - 1.0 - 2.0 * fade).abs() < 1e-12);
        assert!(cycle > 0.0 && cycle < 0.15 * fade && calendar < 1e-6, "{:?}", a.parts());
    }
}

/// Heats one cell at 5 °C a quarter of an hour till it heats itself, then leaves it alone in its calorimeter, as Lei and others
/// did: how hot it gets, °C, and its heat, J.
fn calorimeter(kind: Chemistry, amp_hours: f64, heat_capacity: f64, charge: f64) -> (f64, f64) {
    let spec = cell(kind, amp_hours);
    let alone = Thermal {
        heat_capacity: JoulesPerKelvin::new(heat_capacity),
        adjacent: WattsPerKelvin::ZERO,
        cooling: WattsPerKelvin::ZERO,
        coolant: Kelvin::from_celsius(25.0).unwrap(),
    };
    let mut pack = Pack::new(spec.clone(), 1, alone);
    pack.cells_mut()[0].set_state_of_charge(&spec, charge);
    pack.temperatures[0] = 273.15 + 90.0;
    let (mut heat, mut before) = (0.0, 0.0);
    for k in 0..(48 * 3600 * 2) {
        if k % 1800 == 0 {
            // Heating itself by under 0.02 °C a minute, it is heated on.
            if heat - before < 0.02 * 15.0 * heat_capacity {
                pack.temperatures[0] += 5.0;
            }
            before = heat;
        }
        pack.advance(Amps::ZERO, Seconds::new(0.5));
        heat += pack.power().reactions * 0.5;
        if pack.reactants()[0].spent(reactions(kind)) > 0.999 {
            break;
        }
    }
    (pack.temperatures()[0] - 273.15, heat)
}

/// A burning cell gives what one gave in a calorimeter: 24.9 kJ and 731 °C from a charged 2.2 Ah NMC cell of 41.7 g and
/// 0.95 J/(g K), 7.3 kJ and 259 °C from a 1.1 Ah LFP one of 39.7 g and 1.19 (Lei and others 2017, tables 1 to 3). Half charged it gives half,
/// but for its SEI, and burnt it holds no charge.
#[test]
fn a_burning_cell_gives_what_one_gave_in_a_calorimeter() {
    for (kind, ah, c, hot, gave) in
        [(Chemistry::Nmc, 2.2, 39.6, 731.0, 24_900.0), (Chemistry::Lfp, 1.1, 47.2, 259.0, 7_300.0)]
    {
        let (top, heat) = calorimeter(kind, ah, c, 1.0);
        let (_, half) = calorimeter(kind, ah, c, 0.5);
        println!("{kind:?}: {heat:.0} J and {top:.0} °C, half charged {half:.0} J");
        assert!((heat / gave - 1.0).abs() < 0.02 && (top - hot).abs() < 40.0, "{kind:?}: {heat} J, {top} °C");
        assert!((half / gave - 0.5).abs() < 0.02, "{kind:?} half charged: {half} J");
    }
}

/// Runs four cells in a row with cell 0 nailed (5 mΩ) for 20 minutes; the peak temperature of cells 0 and 1 (K) and
/// the share of cell 1's reaction heat released.
fn nail(adjacent: f64) -> (f64, f64, f64, f64) {
    let mut pack = Pack::new(cell(Chemistry::Nmc, 5.0), 4, thermal(adjacent));
    pack.cells_mut()[0].set_short(0.005);
    let (mut peak0, mut peak1) = (0.0_f64, 0.0_f64);
    for _ in 0..(20 * 60 * 20) {
        pack.advance(Amps::ZERO, Seconds::new(0.05));
        peak0 = peak0.max(pack.temperatures()[0]);
        peak1 = peak1.max(pack.temperatures()[1]);
    }
    assert!(pack.cells()[0].state_of_charge().abs() < 0.06, "burnt, it holds {}", pack.cells()[0].state_of_charge());
    let spent = |k: usize| pack.reactants()[k].spent(reactions(Chemistry::Nmc));
    (peak0, peak1, spent(0), spent(1))
}

/// ST-04 (`machines-storage.md` §6.2; Hatchard et al. 2001). Nailed, cell 0 passes 150 °C and runs away (its
/// reactions spent). Without a barrier (1 W/K between cells) the neighbour is dragged past its own onset and runs away
/// too; with a fire barrier (0.02 W/K) and the cold plate the neighbour stays far below onset and its reactants keep.
#[test]
fn st04_runaway_spreads_without_a_barrier_and_is_arrested_with_one() {
    let (p0, p1, s0, s1) = nail(1.0);
    assert!(p0 > 423.15 && s0 > 0.9, "nailed cell: peak {} °C, spent {s0}", p0 - 273.15);
    assert!(s1 > 0.9, "neighbour without barrier: peak {} °C, spent {s1}", p1 - 273.15);
    let (b0, b1, t0, t1) = nail(0.02);
    assert!(b0 > 423.15 && t0 > 0.9, "nailed cell behind a barrier: spent {t0}");
    assert!(b1 < 273.15 + 80.0 && t1 < 0.01, "neighbour behind a barrier: peak {} °C, spent {t1}", b1 - 273.15);
    println!(
        "ST-04: nailed cell peaks {:.0} °C; neighbour {:.0} °C without barrier, {:.0} °C with",
        p0 - 273.15,
        p1 - 273.15,
        b1 - 273.15
    );
}

/// The books close (`power`): over every step of a pack that pre-charges, balances, carries a 10 Ω short in one cell
/// and is discharged and charged, its chemistry's `Σ E_oc i`, reversible and reactions' heat equal its terminals' `V I`,
/// its cells' heat, its bleed and its pre-charge resistor (to 1e-9 of the chemistry's), as Bernardi's balance gives
/// them term by term.
#[test]
fn the_books_close_through_precharge_balancing_and_a_short() {
    let mut pack = Pack::new(cell(Chemistry::Nmc, 5.0), 6, thermal(1.0)).with_bms(bms());
    let spec = pack.spec().clone();
    for (k, c) in pack.cells_mut().iter_mut().enumerate() {
        c.set_state_of_charge(&spec, 0.6 + 0.01 * k as f64);
    }
    pack.cells_mut()[2].set_short(10.0);
    pack.bms_mut().unwrap().close();
    let dt = Seconds::new(1.0 / 240.0);
    let (mut bled, mut precharged, mut reversible) = (0.0, 0.0, 0.0_f64);
    for k in 0..2_400 {
        let amps = match k {
            0..=9 => 0.01,
            10..=1199 => 5.0,
            _ => -5.0,
        };
        pack.advance(Amps::new(amps), dt);
        let p = pack.power();
        let closes = p.chemical + p.reversible + p.reactions - p.terminal - p.heat - p.bleed - p.precharge;
        assert!(closes.abs() < 1e-9 * p.chemical.abs().max(1.0), "step {k}: {closes} W of {p:?}");
        bled += p.bleed;
        precharged += p.precharge;
        reversible = reversible.max(p.reversible.abs());
    }
    assert!(bled > 0.0 && precharged > 0.0 && reversible > 0.0, "{bled} {precharged} {reversible}");
}

/// Charging at 1 C at 25 °C, the charge lost to side reactions is, by hand, `E_oc ((1 − η) |I| + s q z)` a cell (its
/// charge efficiency and its self-discharge `s` of its charge `q z`): to 1e-6. Its stored energy rises by the
/// chemistry's draw less that.
#[test]
fn a_charge_loses_its_inefficiency_to_side_reactions() {
    let mut pack = Pack::new(cell(Chemistry::Nmc, 5.0), 4, thermal(1.0));
    let spec = pack.spec().clone();
    for c in pack.cells_mut() {
        c.set_state_of_charge(&spec, 0.5);
    }
    pack.thermal_mut().cooling = WattsPerKelvin::new(1.0e6);
    let dt = Seconds::new(1.0 / 240.0);
    for _ in 0..240 {
        pack.advance(Amps::new(-5.0), dt);
    }
    let before: Vec<(f64, f64)> = pack
        .cells()
        .iter()
        .map(|c| (c.open_circuit(&spec) - spec.hysteresis.value() * c.hysteresis(), c.state_of_charge()))
        .collect();
    pack.advance(Amps::new(-5.0), dt);
    let p = pack.power();
    let want: f64 = before
        .iter()
        .map(|&(u, z)| u * ((1.0 - spec.charge_efficiency) * 5.0 + spec.self_discharge * spec.capacity.value() * z))
        .sum();
    assert!((p.side / want - 1.0).abs() < 1e-6, "side {} W, by hand {want} W", p.side);
    assert!((p.stored() + p.chemical + p.side + p.reversible + p.reactions).abs() < 1e-9 * p.chemical.abs());
    assert!(p.stored() > 0.0 && p.side > 0.0);
}

/// Twelve cells at 4.2 V onto a 1 mF load through a relay it senses, stepped at 240 Hz: the load's voltage and the pack's state after
/// `seconds`, its contactors asked to close at the start.
fn onto_a_load(pack: &mut Pack, load: &mut f64, seconds: f64) {
    const LOAD: f64 = 1e-3;
    let dt = Seconds::new(1.0 / 240.0);
    pack.bms_mut().unwrap().sense(Volts::new(*load));
    pack.bms_mut().unwrap().close();
    for _ in 0..(seconds * 240.0) as u32 {
        pack.bms_mut().unwrap().sense(Volts::new(*load));
        // Backward Euler on the load behind the pack's line; the load loses 1 mA for each volt over its bleed.
        let line = pack.companion(dt).map_or((0.0, f64::INFINITY), |(e, r)| (e.value(), r.value()));
        let (c, g) = (LOAD / dt.value(), 1.0 / line.1);
        let next = (c * *load + g * line.0) / (c + g + 1e-3);
        let amps = g * (line.0 - next);
        pack.advance(Amps::new(amps), dt);
        *load = next;
    }
}

/// Closed through its 33 Ω, a pack brings its load up in a tenth of a second or so and its contactors make next to nothing.
/// Its resistor burnt, the load never comes up, and the BMS opens. One that goes by the current alone takes none for a
/// load that is up: its positive contactor makes `E / R` and welds, though the pack still comes off by the other. Closed
/// so again, that one makes the inrush, and the pack is on for good.
#[test]
fn a_pack_closed_onto_an_empty_load_welds_its_contactors_one_by_one() {
    let mut pack = Pack::new(cell(Chemistry::Nmc, 5.0), 12, thermal(1.0)).with_bms(bms());
    let within = pack.cells()[0].companion(pack.spec(), 1.0 / 240.0).1 * 12.0;
    let limit = 0.2 * 12.0 * 4.2 / within;
    let b = pack.bms_mut().unwrap();
    (b.over_current, b.over_voltage) = (f64::INFINITY, 4.3);
    b.set_making_limit(Amps::new(limit));
    let stands = |pack: &Pack| {
        let b = pack.bms().unwrap();
        (b.contactors(), b.fault(), b.welded())
    };
    let mut load = 0.0;
    onto_a_load(&mut pack, &mut load, 1.0);
    assert_eq!(stands(&pack), (Contactors::Closed, None, [false; 2]));
    assert!(load > 48.0 && pack.bms().unwrap().inrush().value() < limit, "{load} V");
    // Opened and its load bled down, the resistor gone.
    let again = |pack: &mut Pack, watches: bool, seconds: f64| {
        let b = pack.bms_mut().unwrap();
        b.open();
        b.reset();
        b.watches = watches;
        b.burn_precharge();
        pack.advance(Amps::ZERO, Seconds::new(1.0 / 240.0));
        onto_a_load(pack, &mut 0.0, seconds);
        stands(pack)
    };
    assert_eq!(again(&mut pack, true, 5.0), (Contactors::Open, Some(Fault::Precharge), [false; 2]));
    assert_eq!(again(&mut pack, false, 0.5), (Contactors::Closed, None, [true, false]));
    println!("inrush {:.0} A, the limit {limit:.0} A", pack.bms().unwrap().inrush().value());
    let on = |pack: &mut Pack| {
        pack.bms_mut().unwrap().open();
        pack.companion(Seconds::new(1.0)).is_some()
    };
    assert!(!on(&mut pack), "the negative one lets go");
    pack.bms_mut().unwrap().watches = true;
    pack.bms_mut().unwrap().close();
    assert_eq!(pack.bms().unwrap().fault(), Some(Fault::Welded), "and it is found before the next close");
    assert_eq!(again(&mut pack, false, 0.5).2, [true; 2]);
    assert!(on(&mut pack), "nothing lets go");
    pack.bms_mut().unwrap().mend();
    assert!(!on(&mut pack));
}

/// Twelve cells at 50.4 V whose insulation falls under 500 Ω a volt, 25.2 kΩ, open themselves. A 1 kΩ body from a live
/// pole to the chassis takes no current from a pack that stands clear, and 9.7 mA through 4.2 kΩ of wet insulation.
#[test]
fn a_pack_opens_as_its_insulation_goes() {
    let mut pack = closed(12);
    let volts = Volts::new(50.4);
    let body = Ohms::new(1000.0);
    assert!(pack.bms().unwrap().touched(volts, body).value() <= 0.0);
    for (ohms, fault) in [(26e3, None), (4.2e3, Some(Fault::Insulation))] {
        pack.bms_mut().unwrap().set_insulation(Ohms::new(ohms));
        pack.advance(Amps::new(1.0), Seconds::new(0.1));
        assert_eq!(pack.bms().unwrap().fault(), fault, "{ohms} Ω");
    }
    let through = pack.bms().unwrap().touched(volts, body).value();
    assert!((through - 50.4 / 5.2e3).abs() < 1e-9, "{through} A");
}

/// Shorted on 1 mΩ, a pack's contactors open on the over-current: under what they can break the arc goes out, over it they weld and the
/// short runs on. A fuse then ends it once its element has had its `∫I² dt`, within a step.
#[test]
fn a_dead_short_past_the_contactors_is_the_fuses() {
    let dt = Seconds::new(1.0 / 240.0);
    let short = |breaks: f64, fuse: Option<f64>| {
        let mut pack = closed(12);
        pack.bms_mut().unwrap().set_breaking_limit(Amps::new(breaks));
        if let Some(rated) = fuse {
            pack.fit_fuse(Amps::new(rated));
        }
        let (mut took, mut passed, mut most) = (0.0, 0.0, 0.0_f64);
        while let Some((e, r)) = pack.companion(dt) {
            let amps = e.value() / (r.value() + 1e-3);
            pack.advance(Amps::new(amps), dt);
            (took, passed, most) = (took + dt.value(), passed + amps * amps * dt.value(), most.max(amps));
            if took > 2.0 {
                break;
            }
        }
        (took, passed, most, pack)
    };
    let (took, _, most, pack) = short(1e9, None);
    let b = pack.bms().unwrap();
    println!("{most:.0} A, broken in {took:.4} s, worn {:.1e}", b.worn());
    assert!(took < 1.5 * dt.value() && b.fault().is_some() && b.welded() == [false; 2]);
    assert!((b.worn() / (most * most / (500.0 * 500.0 * 1000.0)) - 1.0).abs() < 1e-9);
    let (took, _, _, pack) = short(0.5 * most, None);
    assert!(took > 2.0 && pack.bms().unwrap().welded() == [true; 2], "it ran on {took} s");
    let rated = most / 12.0;
    let (took, passed, _, pack) = short(0.5 * most, Some(rated));
    let fuse = pack.fuse().unwrap();
    println!("fused in {took:.4} s on {passed:.0} A²s of {:.0}", fuse.melts_on());
    assert!(fuse.is_blown() && passed > fuse.melts_on());
    assert!(passed < fuse.melts_on() * 1.35 + 1.1 * most * most * dt.value(), "{passed}");
}

/// The same short behind a truck's fuse, made for 58 V: it melts as soon as the right one and the short goes on, through its arc, with 58 V and what the
/// arc's roots take off the pack's. Its books close with the arc's heat in them, and the arc dies once the short is taken off.
#[test]
fn a_fuse_made_for_a_truck_burns_on() {
    let dt = Seconds::new(1.0 / 960.0);
    let mut pack = Pack::new(cell(Chemistry::Nmc, 150.0), 96, thermal(3.0));
    pack.put_fuse(Fuse::new(Amps::new(350.0)).made_for(Volts::new(58.0)));
    let mut last = [0.0; 2];
    for step in 0..480 {
        let (e, r) = pack.companion(dt).unwrap();
        let amps = e.value() / (r.value() + 1e-3);
        let volts = pack.advance(Amps::new(amps), dt).value();
        let p = pack.power();
        let closes = p.chemical + p.reversible + p.reactions - p.terminal - p.heat - p.arc;
        assert!(closes.abs() < 1e-6 * p.chemical, "{closes} W of {}", p.chemical);
        if step == 0 || step == 479 {
            last[usize::from(step > 0)] = amps;
            assert!((volts / (amps * 1e-3) - 1.0).abs() < 1e-6, "{volts} V at {amps} A");
        }
    }
    let (burning, heat) = pack.fuse().unwrap().arcing();
    println!(
        "{:.0} A, then {:.0} A half a second on; the arc has given {:.0} kJ",
        last[0],
        last[1],
        heat.value() / 1e3
    );
    assert!(burning && last[1] > 0.5 * last[0] && heat.value() > 0.4 * 58.0 * last[1]);
    pack.advance(Amps::ZERO, dt);
    assert!(pack.companion(dt).is_none());
}

/// It carries its rating for good and twice that for some twenty seconds, as such fuses' curves have it.
#[test]
fn a_fuse_holds_its_rating_and_melts_on_an_overload() {
    let melts = |amps: f64| {
        let mut f = Fuse::new(Amps::new(350.0));
        (0..240 * 1200).find(|_| {
            f.step(amps, 1.0 / 240.0);
            f.is_blown()
        })
    };
    assert_eq!(melts(350.0), None);
    let twice = f64::from(melts(700.0).unwrap()) / 240.0;
    assert!((10.0..60.0).contains(&twice), "{twice} s");
}

/// A nail through a cell between neighbours that draw its heat off ten times as well as bare cells do: its rest never gets to 150 °C
/// by itself on the short alone, and with nothing hotter in it than its mean it only drained. What the nail heats lights within two seconds,
/// and a fire goes through the cell in some six: charged full an NMC cell burns out, one charged to two fifths, an iron phosphate and
/// a titanate cell only drain, and a weak short of 10 Ω warms its place by a few kelvins.
#[test]
fn a_nail_lights_a_cell_however_well_its_neighbours_cool_it() {
    let run = |kind: Chemistry, charge: f64, ohms: f64| {
        // 18, 43 and 30 J/K an amp-hour, by what the cells of the calorimeters weigh.
        let holds = match kind {
            Chemistry::Nmc => 900.0,
            Chemistry::Lfp => 2_150.0,
            _ => 1_500.0,
        };
        let spec = cell(kind, 50.0);
        let cold = Thermal {
            heat_capacity: JoulesPerKelvin::new(holds),
            adjacent: WattsPerKelvin::new(10.0),
            cooling: WattsPerKelvin::new(1.0),
            coolant: Kelvin::new(298.15).unwrap(),
        };
        let mut pack = Pack::new(spec.clone(), 5, cold);
        for c in pack.cells_mut() {
            c.set_state_of_charge(&spec, charge);
        }
        pack.cells_mut()[2].set_short(ohms);
        let (mut lit, mut through, mut over, mut made, mut stored) = (None, None, 0.0_f64, 0.0, 0.0);
        for k in 0..240 * 120 {
            pack.advance(Amps::ZERO, Seconds::new(1.0 / 240.0));
            let (spot, t) = (pack.spots()[2], f64::from(k) / 240.0);
            over = over.max(spot.over);
            lit = lit.or(spot.left.map(|_| t));
            through = through.or(spot.left.filter(|l| *l <= 0.0).map(|_| t));
            made += pack.power().heat / 240.0;
            stored = 0.01 * holds * spot.over;
        }
        let kept: f64 = pack.temperatures().iter().map(|t| holds * (t - 298.15)).sum();
        let peak = pack.temperatures()[2] - 273.15;
        println!(
            "{kind:?} at {charge}, {ohms} Ω: lit {lit:?}, through {through:?}, {over:.0} K over, {peak:.0} °C after"
        );
        assert!(kept + stored < made && kept + stored > 0.7 * made, "{kept} and {stored} J of {made}");
        (lit, through, over, pack.reactants()[2].spent(reactions(kind)))
    };
    let (lit, through, _, spent) = run(Chemistry::Nmc, 1.0, 0.005);
    assert!(lit.unwrap() < 2.0 && (3.0..12.0).contains(&(through.unwrap() - lit.unwrap())) && spent > 0.99, "{spent}");
    for (kind, charge) in [(Chemistry::Nmc, 0.4), (Chemistry::Lfp, 1.0), (Chemistry::Lto, 1.0)] {
        assert!(run(kind, charge, 0.005).0.is_none(), "{kind:?} at {charge}");
    }
    assert!(run(Chemistry::Nmc, 1.0, 10.0).2 < 5.0);
}
