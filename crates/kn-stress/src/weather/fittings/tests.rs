//! The yard's glass, filters and solar shed under the lab's weathers.

use kn_couple_weather::bonnet::Lies;

use super::*;
use crate::weather::{Scenario, Storm};

fn after(scenario: Scenario, hours: f64) -> Storm {
    let at = (Meters::new(4_000.0), Meters::new(4_000.0));
    let mut storm = Storm::new(scenario.world(32, 7), scenario.start()).with_yard(at);
    storm.skip_by(Seconds::new(hours * 3_600.0));
    storm
}

/// An hour of freezing rain shuts the parked pickup's windscreen under ice, while the demister and the wipers keep the other's
/// clear. An hour of blizzard buries the first and starts to pack the second's air filter;
/// at a degree over freezing its wet snow slides off the shed's steep panels.
#[test]
fn ice_and_snow_shut_what_stands_and_not_what_is_kept_clear() {
    let ice = after(Scenario::FreezingRain, 1.0);
    let [parked, runs] = ice.yard().unwrap().fittings().cars();
    println!("freezing rain: {parked:?}\n{runs:?}");
    assert!(parked.clear < 0.3 && parked.bears[1] > 200.0 && parked.wipes.is_none(), "{parked:?}");
    assert!(runs.clear > 0.7 && runs.wipes.is_some_and(|(a, held)| a > 20.0 && !held), "{runs:?}");
    let snow = after(Scenario::Blizzard, 1.0);
    let fittings = snow.yard().unwrap().fittings();
    let ([parked, runs], shed) = (fittings.cars(), fittings.shed());
    let air = snow.weather().weather(Meters::new(4_000.0), Meters::new(4_000.0)).unwrap();
    println!("blizzard: {:.1} °C {:?} {parked:?}\n{runs:?}\n{shed:?}", air.temperature.to_celsius(), air.kind);
    assert!(
        parked.clear < 0.12 && runs.clear > 0.5 && runs.filter > 1.2 && parked.filter == 1.0,
        "{parked:?} {runs:?}"
    );
    assert!(shed.snow.value() == 0.0 && shed.on, "{shed:?}");
}

/// Over a clear day and night the shed's panels make many times what it uses and its battery fills; full, they make no more than it uses.
/// Saved and read back over the same storm it is bit for bit what it was.
#[test]
fn the_shed_lives_off_the_sun() {
    let mut storm = after(Scenario::Clear, 0.0);
    let hour = |storm: &Storm| storm.now().value().rem_euclid(86_400.0) / 3_600.0;
    let mut hours = Vec::new();
    for _ in 0..26 {
        storm.skip_by(Seconds::new(3_600.0));
        hours.push((hour(&storm), storm.yard().unwrap().fittings().shed()));
    }
    for (h, shed) in &hours {
        println!("{h:.1}: {shed:?}");
    }
    // The oak to its west and south takes the afternoon's sun and leaves the morning's.
    let oak = |from: f64, to: f64| {
        let within = hours.iter().filter(|(h, _)| (from..to).contains(h)).map(|(_, s)| s.oak.0);
        within.fold([1.0_f64, 0.0], |[least, most], o| [least.min(o), most.max(o)])
    };
    assert!(oak(7.0, 11.0)[0] == 1.0 && oak(14.0, 19.0)[0] < 0.9, "{hours:?}");
    let most = hours.iter().map(|(_, s)| s.power[0].value()).fold(0.0, f64::max);
    let shed = hours.last().unwrap().1;
    let [makes, uses] = shed.power;
    assert!(most > 5.0 * uses.value() && shed.on && shed.light.value() > 200.0, "{most} {shed:?}");
    assert!(shed.charge > 0.95 && shed.charge < 1.0 && makes.value() < 0.5 * most, "{shed:?}");
    let yard = storm.yard().unwrap();
    let bytes = yard.save().unwrap();
    let world = Scenario::Clear.world(32, 7);
    let mut fresh = super::super::Yard::new(&world, yard.place(), Scenario::Clear.start());
    fresh.load(&bytes).unwrap();
    assert_eq!(fresh.fittings().shed(), shed);
    assert_eq!(fresh.save().unwrap(), bytes);
}

/// The shed's battery in its black box outside, through a clear day and night of 15 to 21 °C: 17 K over the air in the afternoon, a degree under it before dawn.
#[test]
fn the_battery_box_bakes_by_day_and_cools_by_night() {
    let mut storm = after(Scenario::Clear, 0.0);
    let (mut over, mut under) = (0.0_f64, 0.0_f64);
    for _ in 0..24 {
        storm.skip_by(Seconds::new(3_600.0));
        let cells = storm.yard().unwrap().fittings().shed().cells;
        let air = storm.weather().weather(Meters::new(4_000.0), Meters::new(4_000.0)).unwrap().temperature.value();
        over = over.max(cells[1].value() - air);
        under = under.max(air - cells[0].value());
    }
    println!("{over:.1} K over the air, {under:.1} K under it");
    assert!((8.0..22.0).contains(&over) && (0.5..3.0).contains(&under));
}

/// A dry day's parked pickup lets its window down in three seconds and up again. After an hour of freezing rain the switch does nothing: the
/// glass is frozen to its seals, its motor stalls, and tried again and again it cuts out. Saved and read back it stands as it did.
#[test]
fn freezing_rain_holds_the_parked_pickups_window() {
    let tried = |storm: &mut Storm, seconds: u32| {
        storm.try_window();
        let mut most = 0.0_f64;
        for _ in 0..seconds * 240 {
            storm.step();
            most = most.max(storm.yard().unwrap().fittings().door().draws.value());
        }
        (storm.yard().unwrap().fittings().door(), most)
    };
    let mut dry = after(Scenario::Clear, 0.0);
    let ((down, a), (up, b)) = (tried(&mut dry, 5), tried(&mut dry, 5));
    println!("{down:?} {a} A\n{up:?} {b} A");
    assert!(down.open[0] == down.open[1] && up.open[0].value() <= 0.0 && down.draws.value() == 0.0);
    let mut iced = after(Scenario::FreezingRain, 1.0);
    let (first, most) = tried(&mut iced, 7);
    let (second, _) = tried(&mut iced, 5);
    println!("{first:?} {most} A\n{second:?}");
    assert!(first.held && first.open[0].value() <= 0.0 && most > 24.0 && !first.cut && second.cut);
    let yard = iced.yard().unwrap();
    let world = Scenario::FreezingRain.world(32, 7);
    let mut fresh = super::super::Yard::new(&world, yard.place(), Scenario::FreezingRain.start());
    fresh.load(&yard.save().unwrap()).unwrap();
    assert_eq!(fresh.fittings().door(), second);
}

/// The parked pickup's bonnet, lifted on a mild day, stays up on its struts and is pulled shut again. Ten years older they are weaker, and at last they let it fall. Saved and read back it stands as it did.
#[test]
fn the_parked_pickups_bonnet_stays_up_until_its_struts_are_old() {
    let mut storm = after(Scenario::Clear, 0.0);
    let tried = |storm: &mut Storm, seconds: u32| {
        storm.try_hood(false);
        for _ in 0..seconds * 240 {
            storm.step();
        }
        storm.yard().unwrap().fittings().hood()
    };
    let up = tried(&mut storm, 10);
    println!("{up:?}");
    assert!(up.lies == Lies::Up && up.angle.value() > 0.75);
    let yard = storm.yard().unwrap();
    let world = Scenario::Clear.world(32, 7);
    let mut fresh = super::super::Yard::new(&world, yard.place(), Scenario::Clear.start());
    fresh.load(&yard.save().unwrap()).unwrap();
    assert_eq!(fresh.fittings().hood(), up);
    assert_eq!(tried(&mut storm, 6).lies, Lies::Shut);
    (0..3).for_each(|_| storm.try_hood(true));
    let old = tried(&mut storm, 12);
    println!("{old:?}");
    assert!(old.lies == Lies::Shut && old.slammed.value() > 1.0 && old.struts.1 < 0.7);
    storm.try_hood(true);
    assert!((storm.yard().unwrap().fittings().hood().struts.1 - 1.0).abs() < 1e-9);
}

/// Its heated windscreen clears the parked pickup's glass of what freezing rain has laid on it while it runs, but for the strip a branch has
/// cracked, whose wires are cut.
#[test]
fn a_cracked_heated_windscreen_keeps_a_white_strip() {
    let mut storm = after(Scenario::FreezingRain, 0.5);
    storm.heat(true);
    storm.heat(false);
    storm.skip_by(Seconds::new(300.0));
    let glass = storm.yard().unwrap().fittings().cars()[0].heated.unwrap();
    println!("{glass:.2?}");
    assert!(glass.on && glass.power.value() > 400.0 && glass.drawn > 3.0 && glass.whole < 0.7);
    assert!(glass.strips[7] > glass.strips[2] + 0.25, "{:?}", glass.strips);
}
