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

/// Its belt slack, it squeals as the engine warms and its fan asks more: the pump and the fan lag, the metal runs hotter while the thermostat still holds
/// the water, and the belt wears away in some fifteen hours of it.
#[test]
fn a_slack_belt_squeals_and_wears_away() {
    let (sound, _) = after(Trouble::None, 400.0, 240.0);
    assert!(sound.belt.0 >= 1.0 && sound.belt.1 <= 0.0, "{sound:?}");
    let (r, _) = after(Trouble::Slack, 400.0, 240.0);
    println!("sound {:.0?} C, slack {:.0?} C on {:?}", sound.celsius, r.celsius, r.belt);
    assert!(r.belt.0 < 0.9 && r.celsius[1] > sound.celsius[1] + 4.0, "{r:?}");
    let hours = 240.0 / 3600.0 / r.belt.1;
    assert!((5.0..40.0).contains(&hours), "it lasts {hours} h");
}

/// The oil line cut, the gallery loses its pressure at once, the sump runs out and the engine all but stands, its bearings dragging it down.
#[test]
fn without_oil_it_seizes() {
    let (r, _) = after(Trouble::Oil, 350.0, 60.0);
    assert!(r.oil.0 < 0.1 && r.oil.1 < 2.0 && r.rpm < 350.0, "{r:?}");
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
    assert!(r.smoke[2] > 0.03, "{r:?}");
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

/// Its soot filter full, the exhaust is backed up and the boost is down for it. Kept working it heats its catalyst, and late
/// fuel from its own tank burns the filter clean in some five minutes; on no load the catalyst never lights and it stays full.
#[test]
fn a_full_soot_filter_clears_only_at_work() {
    let (sound, _) = after(Trouble::None, 350.0, 5.0);
    let (full, mut e) = after(Trouble::SootFilter, 350.0, 5.0);
    let ([held, _, back], [_, _, clean]) = (full.filter, sound.filter);
    assert!(held > 15.0 && back > 4.0 * clean && full.boost < 0.9 * sound.boost && full.burning.0, "{full:?}");
    assert!(e.run(400.0));
    let r = e.reading();
    assert!(r.filter[0] < 0.1 && (600.0..900.0).contains(&r.filter[1]) && r.burning == (false, false), "{r:?}");
    assert!(sound.fuel.2 - r.fuel.2 > 400.0 / 60.0 * 0.285, "{r:?}");
    let (r, _) = after(Trouble::SootFilter, 0.0, 200.0);
    assert!(r.filter[0] > 15.9 && r.burning == (true, false), "{r:?}");
}

/// A head gasket blown by two square millimetres, the engine still carries a light load, losing coolant that it blows out as steam.
/// Stopped, it comes to rest anywhere but with that cylinder's piston rising, which the next one's gas drives on past its lost
/// compression; barred round half a turn at a time, it is there at one place or two of four. The pressure left in its cooling drives
/// 70 cm³ to over a litre into the cylinder, the least where gas shut in holds it off longest.
/// There it locks on its starter; from the others it pushes the water out and runs. The oil has taken what seeped past the rings.
#[test]
fn a_blown_gasket_locks_it_where_that_piston_rises() {
    let mut locked = Vec::new();
    for k in 0..4 {
        let (r, mut e) = after(Trouble::Gasket, 100.0, 20.0);
        assert!((r.rpm - 1_800.0).abs() < 30.0 && r.coolant.0 < 16.0 && r.water[0] > 5.0, "{r:?}");
        e.set_load(0.0);
        e.turn_key();
        while e.reading().rpm > 1.0 {
            assert!(e.run(0.1));
        }
        let to = e.shaft.0 + f64::from(k) * PI;
        for _ in 0..480 {
            if e.shaft.0 < to {
                e.shaft.1 = 15.0;
                assert!(e.step());
            }
        }
        assert!(e.shaft.0 >= to, "it cannot be barred round");
        e.shaft.1 = 0.0;
        assert!(e.run(80.0));
        let r = e.reading();
        assert!(r.rpm < 1.0 && r.water[1] > 50.0 && r.water[2] > 5e-4, "{r:?}");
        e.turn_key();
        assert!(e.run(5.0));
        let r = e.reading();
        assert!(if r.locked.0 { r.rpm < 1.0 && r.cranking } else { r.rpm > 1_700.0 }, "{r:?}");
        locked.push(r.locked.0);
    }
    assert!((1..4).contains(&locked.iter().filter(|&&l| l).count()), "{locked:?}");
}

/// Three minutes at full load warm its exhaust line, and its stack blows 25 m/s and more and its cap stands up in the jet; idling at no load
/// it hangs a third as far open. A morning at −20 °C puts steam over it once its line has cooled, where a warm one shows none.
#[test]
fn its_stack_shows_how_it_works() {
    let (loaded, _) = after(Trouble::None, 400.0, 180.0);
    let (idle, _) = after(Trouble::None, 0.0, 5.0);
    let (frost, _) = after(Trouble::Frost, 0.0, 240.0);
    assert!(loaded.stack.gas.0 > 25.0 && loaded.stack.cap > 60.0 && loaded.stack.steam.is_none(), "{:?}", loaded.stack);
    assert!(idle.stack.gas.0 < 0.5 * loaded.stack.gas.0 && idle.stack.cap < 0.6 * loaded.stack.cap, "{:?}", idle.stack);
    // A working diesel's manifold is far short of red, and its filter leaves a panel clean.
    let (iron, black) = (loaded.stack.manifold, loaded.stack.blackened);
    assert!((330.0..450.0).contains(&iron.0) && !iron.1 && black > 0.0 && black < 1e-3, "{iron:?} {black}");
    assert!(idle.stack.steam.is_none() && frost.stack.steam.is_some(), "{:?}", frost.stack);
}

/// Idling into a ground blizzard its radiator is cold behind a shut thermostat, and in ten minutes snow fills its grille; put to work then,
/// it runs hot, where one with its grille still partly open works at its thermostat's warmth.
#[test]
fn snow_packs_the_grille_of_an_engine_that_idles() {
    let (r, mut e) = after(Trouble::Snow, 0.0, 600.0);
    println!("{r:?}");
    assert!(r.grille > 0.9 && r.celsius[0] < 90.0, "{r:?}");
    e.set_load(400.0);
    e.run(240.0);
    let hot = e.reading();
    println!("{hot:?}");
    let (works, _) = after(Trouble::Snow, 400.0, 240.0);
    println!("{works:?}");
    assert!(works.grille < 0.7 && works.celsius[0] < 90.0, "{works:?}");
    assert!(hot.grille > 0.9 && hot.celsius[0] > works.celsius[0] + 12.0, "{hot:?} {works:?}");
}

/// A blown manifold gasket hisses the exhaust out before the turbine: less boost, and at this load still enough.
#[test]
fn a_blown_manifold_gasket_costs_boost() {
    let (sound, _) = after(Trouble::None, 400.0, 30.0);
    let (r, _) = after(Trouble::Manifold, 400.0, 30.0);
    assert!(r.boost < sound.boost - 0.1 && r.leaks > 5.0 && sound.leaks <= 0.0, "{r:?} {sound:?}");
}

/// At a part load exhaust let back in takes a third of the NOx, and the catalyst most of the rest once it is hot. Without DEF the
/// tailpipe gives what the engine makes, and the controller holds the engine to three quarters.
#[test]
fn without_def_its_nox_goes_out_and_it_is_held_back() {
    let (sound, _) = after(Trouble::None, 300.0, 120.0);
    let [made, left] = sound.nox;
    assert!(made > 5.0 && left < 0.3 * made && sound.def[2] >= 1.0 && sound.def[0] < 1.0, "{sound:?}");
    let (dry, mut e) = after(Trouble::Def, 300.0, 120.0);
    assert!(dry.nox[1] > 0.95 * dry.nox[0] && (dry.def[2] - 0.75).abs() < 1e-9, "{dry:?}");
    // It cannot hold 400 N·m at its set speed any more, which it can with DEF in its tank.
    e.set_load(400.0);
    assert!(e.run(30.0));
    let (held, mut free) = (e.reading().rpm, after(Trouble::None, 400.0, 30.0).1);
    assert!(free.run(1.0) && held < free.reading().rpm - 100.0, "{held} {}", free.reading().rpm);
}

/// On a morning at -20 °C its DEF is ice, and it is let run without; its warm water thaws enough of it to dose with within the time the
/// rules give, 70 minutes, though an engine that idles never gets its catalyst hot enough to use it.
#[test]
fn frozen_def_thaws_as_it_works() {
    // With nothing on it: its summer diesel waxes too, and under a load it would starve.
    let (r, mut e) = after(Trouble::Frost, 0.0, 5.0);
    assert!(r.def[1] <= 0.0 && r.def[2] >= 1.0, "{r:?}");
    let mut minutes = 0;
    while e.reading().def[1] < 0.05 && minutes < 70 {
        assert!(e.run(60.0));
        minutes += 1;
    }
    println!("liquid after {minutes} minutes: {:.2?}", e.reading().def);
    assert!((3..70).contains(&minutes), "{:?}", e.reading());
}
