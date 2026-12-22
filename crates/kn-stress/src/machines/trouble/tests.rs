//! Each trouble's course on the bench.

use super::*;

/// The engine started, on a brake of `load` for `warm` s, then `trouble` for `then` s more.
fn after(trouble: Trouble, load: f64, then: f64) -> (TroubleReading, TroubledEngine) {
    let mut e = TroubledEngine::new().unwrap();
    e.turn_key();
    assert!(e.run(6.0));
    let r = e.reading();
    assert!((r.rpm - 1_800.0).abs() < 40.0 && !r.cranking, "it did not start: {r:?}");
    e.set_load(load);
    assert!(e.run(20.0));
    e.make(trouble);
    let settled = e.run(then);
    assert!(settled, "{trouble:?}");
    (e.reading(), e)
}

/// With nothing wrong it holds 350 N·m at 1,800 rpm, its water in its thermostat's band, its oil under 115 °C at 2 bar and
/// more, and nothing harmed.
#[test]
fn a_sound_engine_works_all_day() {
    let (r, _) = after(Trouble::None, 350.0, 180.0);
    let [water, _, oil] = r.celsius;
    assert!((78.0..96.0).contains(&water) && (90.0..115.0).contains(&oil) && r.oil.0 > 2.0, "{r:?}");
    assert!((r.rpm - 1_800.0).abs() < 30.0 && r.fuel.0 > 0.99 && r.harm[0] <= 0.0 && r.harm[1] <= 0.0, "{r:?}");
}

/// Its belt off, it boils over: the water is lost and the metal goes on
/// heating behind a gauge that has nothing left to read.
#[test]
fn without_its_belt_it_boils_dry() {
    let (r, _) = after(Trouble::Belt, 400.0, 580.0);
    assert!(r.coolant.0 < 9.0 && r.celsius[1] > 125.0, "{r:?}");
}

/// The oil line cut, the gallery loses its pressure at once, the sump runs out and the engine all but stands, its bearings dragging it down.
#[test]
fn without_oil_it_seizes() {
    let (r, _) = after(Trouble::Oil, 350.0, 60.0);
    assert!(r.oil.0 < 0.1 && r.oil.1 < 2.0 && r.rpm < 300.0, "{r:?}");
}

/// Its turbocharger's shaft gone, it still pulls, smoking; its key turned off with the brake let go, it runs away on its
/// oil. The flap in its intake stops it.
#[test]
fn a_worn_turbocharger_runs_it_away() {
    let (r, mut e) = after(Trouble::Turbo, 350.0, 20.0);
    assert!(r.boost < 0.05 && r.smoke[2] > 0.5 && r.rpm > 1_700.0, "{r:?}");
    e.set_load(0.0);
    e.turn_key();
    e.run(10.0);
    assert!(e.reading().rpm > 2_800.0, "{:?}", e.reading());
    e.shut();
    e.run(15.0);
    assert!(e.reading().rpm < 1.0, "{:?}", e.reading());
}

/// On a slope with its tank half empty the pick-up comes out of the fuel; the engine stops within a minute with fuel in
/// the tank and gas in its filter.
#[test]
fn on_a_slope_it_runs_out_of_fuel_with_some_left() {
    let (r, _) = after(Trouble::Slope, 350.0, 60.0);
    let (share, gas, left) = r.fuel;
    assert!(r.rpm < 1.0 && share < 0.05 && gas > 0.1 && left > 14.0, "{r:?}");
}

/// Dead or worn, one cylinder of four costs what it gives: the other three hold the brake at more fuel each, and at a brake
/// they cannot hold the engine sinks. A clogged fuel filter stops it at a load it carried.
#[test]
fn lost_cylinders_and_fuel_show_at_full_load() {
    let (r, _) = after(Trouble::Injector, 200.0, 20.0);
    assert!((r.rpm - 1_800.0).abs() < 40.0, "{r:?}");
    let (r, _) = after(Trouble::Rings, 350.0, 30.0);
    assert!(r.smoke[2] > 0.05, "{r:?}");
    let (r, _) = after(Trouble::FuelFilter, 350.0, 30.0);
    assert!(r.rpm < 1_000.0, "{r:?}");
}

/// In dust with its filter torn its rings open by a sixth in a minute.
#[test]
fn dust_wears_it() {
    let (r, _) = after(Trouble::Dust, 350.0, 60.0);
    assert!((1.1..1.3).contains(&r.harm[2]), "{r:?}");
}

/// Filled to the brim with its cap blocked, it runs until the 0.6 L of air over its fuel is stretched to some half an atmosphere's
/// vacuum, and stops with a full tank. Water in its tank is through the filter's bowl in seconds and stalls it,
/// and what went through the injectors has eaten some of them for good.
#[test]
fn a_blocked_cap_and_water_reach_it_through_its_tank() {
    let (r, mut e) = after(Trouble::Cap, 350.0, 10.0);
    assert!(r.fuel.0 > 0.99 && r.tank.0 > 0.02, "{r:?}");
    let mut most = 0.0_f64;
    while e.reading().rpm > 900.0 && e.reading().time < 400.0 {
        e.run(5.0);
        most = most.max(e.reading().tank.0);
    }
    let r = e.reading();
    println!("cap: stopped at {:.0} s, {most:.2} bar of vacuum, {:.1} L left", r.time, r.fuel.2);
    assert!((30.0..300.0).contains(&r.time) && (0.35..0.65).contains(&most) && r.fuel.2 > 223.0, "{r:?}");
    let (r, _) = after(Trouble::Water, 200.0, 60.0);
    println!("water: bowl {:.2}, injectors {:.2}, {:.0} rpm", r.tank.1, r.tank.2, r.rpm);
    assert!(r.rpm < 1.0 && r.tank.1 > 0.99 && r.tank.2 < 0.99, "{r:?}");
}
