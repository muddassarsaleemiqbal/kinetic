//! The fault rules' readings against hand values, the tools that find them, and Quick Service's invariant: inserts,
//! fluids and grease serviced, structure and modules listed and left exactly as they were.

use kn_fatigue::{Detail, HotSpot, Stage};
use kn_units::{CubicMetersPerSecond, PascalSeconds, SquareMetersPerSecond};
use kn_units::{Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Newtons, Ohms, Pascals, Seconds, SquareMeters};
use kn_wear::{Bearing, BrakeFluid, Bush, Filter, Grade, Hose, Oil, Pad};

use crate::{Fix, Inspect, Reading, Tool, inspect, quick_service};

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1e-300)
}

/// A 10 mm organic pad of 50 cm² rubbed 253.3 km under 10 kN at room temperature: Archard's
/// k F s / A = 1.5e-14 × 1e4 × 253,333 / 5e-3 = 7.6 mm worn, 2.4 mm left (the fade term adds 7e-7).
fn worn_pad() -> Pad {
    let mut pad = Pad::organic(SquareMeters::new(5e-3), Meters::new(10e-3));
    pad.rub(Newtons::new(1e4), Meters::new(253_333.33), Kelvin::STANDARD_AMBIENT);
    pad
}

/// A 6 µm-rated filter of 50 g capacity loaded 1 % past its capacity: its drop at rated flow passes the terminal.
fn clogged_filter() -> Filter {
    let flow = CubicMetersPerSecond::new(1e-3);
    let mut filter = Filter::new(
        75.0,
        Kilograms::new(0.05),
        (Pascals::new(0.2e5), Pascals::new(2.5e5)),
        (flow, PascalSeconds::new(0.03)),
        None,
    );
    let inlet = KilogramsPerCubicMeter::new(0.1);
    let step = Seconds::new(1.01 * 0.05 / (filter.efficiency() * 0.1 * 1e-3));
    filter.pass(flow, PascalSeconds::new(0.03), inlet, step);
    filter
}

/// A weld detail of 80 MPa cycled at 200 MPa until its crack shows.
fn cracked_weld() -> HotSpot {
    let mut weld = HotSpot::new(Detail::welded(Pascals::new(80e6)));
    for cycle in 0..200_000_u32 {
        let peak = if cycle % 2 == 0 { 200e6 } else { 0.0 };
        weld.sample(Pascals::new(peak));
        if matches!(weld.stage(), Stage::Growing { .. }) {
            break;
        }
    }
    weld
}

/// A bearing that has run 85 % of its modified life: past the 80 % where it spalls.
fn spalling_bearing() -> Bearing {
    let mut bearing = Bearing::ball(Newtons::new(30e3), Newtons::new(1e3));
    let load = Newtons::new(5e3);
    let revolutions = 0.85 * bearing.modified_life(load, 1.0, 0.5);
    bearing.turn(revolutions, load, 1.0, 0.5);
    bearing
}

#[test]
fn a_worn_pad_reads_its_lining_left_and_shows_only_to_the_torch() {
    let pad = worn_pad();
    let found = inspect(&[&pad], &[Tool::TORCH]);
    let [fault] = found.as_slice() else { panic!("one fault, got {found:?}") };
    let Reading::Length(left) = fault.reading else { panic!("a length") };
    assert!(close(left.value(), 2.4e-3, 1e-5), "left {}", left.value());
    assert_eq!(fault.fix, Fix::Swap);
    assert!(inspect(&[&pad], &[]).is_empty(), "nothing without a tool");
    assert!(inspect(&[&pad], &[Tool::MULTIMETER, Tool::JACK]).is_empty(), "the wrong tools find nothing");
    assert_eq!(fault.engineering(), "brake pad: 2.4 mm");
}

#[test]
fn a_pad_short_of_its_service_threshold_and_fresh_fluid_show_no_fault() {
    let mut pad = Pad::organic(SquareMeters::new(5e-3), Meters::new(10e-3));
    pad.rub(Newtons::new(1e4), Meters::new(240_000.0), Kelvin::STANDARD_AMBIENT);
    let mut fluid = BrakeFluid::fresh(Grade::Dot4);
    fluid.water = 0.029;
    let mut found = Vec::new();
    pad.faults(&mut found);
    fluid.faults(&mut found);
    assert!(found.is_empty(), "7.2 mm worn and 2.9 % water are not due: {found:?}");
}

#[test]
fn readings_print_in_workshop_units() {
    assert_eq!(Reading::Length(Meters::new(2.4e-3)).to_string(), "2.4 mm");
    assert_eq!(Reading::Length(Meters::new(36e-6)).to_string(), "36 µm");
    assert_eq!(Reading::Pressure(Pascals::new(2.5e5)).to_string(), "2.50 bar");
    assert_eq!(Reading::Resistance(Ohms::new(0.05)).to_string(), "50 mΩ");
    assert_eq!(Reading::Resistance(Ohms::new(2.5e6)).to_string(), "2.5 MΩ");
    assert_eq!(Reading::Share(0.031).to_string(), "3.1 %");
    assert_eq!(Reading::Resistance(Ohms::new(f64::INFINITY)).to_string(), "open circuit");
}

/// Quick Service on a run-down machine: the pads, wet fluid, sooty oil, clogged filter and dry joint are serviced; the
/// knocking bush, spalling bearing, weeping hose and cracked weld are listed and left bit for bit as they were.
#[test]
fn quick_service_services_inserts_and_fluids_and_lists_the_rest_untouched() {
    let mut pad = worn_pad();
    let mut fluid = BrakeFluid::fresh(Grade::Dot4);
    fluid.water = 0.035;
    let mut oil = Oil::engine(SquareMetersPerSecond::new(100e-6), SquareMetersPerSecond::new(14e-6));
    oil.add_soot(0.032);
    let mut filter = clogged_filter();
    let mut bush = Bush::new(Meters::new(0.05), Meters::new(0.06), 1e-15, Meters::new(0.1e-3));
    bush.grease = 0.1;
    bush.turn(Newtons::new(1e5), kn_units::Radians::new(5e5));
    let mut bearing = spalling_bearing();
    let mut hose = Hose::braided(Pascals::new(200e5), SquareMeters::new(30e-6));
    hose.heat(Seconds::new(8_500.0 * 3600.0), kn_wear::Elastomer::Nitrile.limit());
    let mut weld = cracked_weld();
    let (bearing_was, hose_was, weld_was, bush_play) = (bearing, hose, weld.clone(), bush.clearance_now());

    let report = quick_service(&mut [
        &mut pad,
        &mut fluid,
        &mut oil,
        &mut filter,
        &mut bush,
        &mut bearing,
        &mut hose,
        &mut weld,
    ]);

    let done: Vec<&str> = report.done.iter().map(|fault| fault.part).collect();
    assert_eq!(done, ["brake pad", "brake fluid", "oil", "filter element", "pin bush"]);
    assert!(report.done.iter().all(|fault| fault.fix.quick()));
    let listed: Vec<&str> = report.listed.iter().map(|fault| fault.part).collect();
    assert_eq!(listed, ["pin bush", "bearing", "hose", "weld"]);
    assert!(report.listed.iter().all(|fault| !fault.fix.quick()));

    assert_eq!(pad.worn(), Meters::new(0.0));
    assert_eq!(fluid, BrakeFluid::fresh(Grade::Dot4));
    assert_eq!((oil.soot(), oil.oxidation(), oil.shear()), (0.0, 0.0, 0.0));
    assert_eq!(filter.dirt(), Kilograms::new(0.0));
    assert!((bush.grease - 1.0).abs() < f64::EPSILON && bush.clearance_now() == bush_play);
    assert_eq!((bearing, hose, weld), (bearing_was, hose_was, weld_was));
}
