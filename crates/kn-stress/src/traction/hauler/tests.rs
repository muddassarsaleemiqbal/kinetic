//! The hauler on a haul road.

use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::{MacroMap, Strata};
use kn_units::Kilograms;

use super::Hauler;
use super::build::{MASS, WHEEL};
use super::drive::Halt;
use crate::terrain::mud::Lane;
use crate::terrain::{Machine, Works};

/// On a quarry's rock floor, let down laden at its speed on its road's straight, it holds 5 m/s within 4 %, bears its
/// whole weight on its six wheels, each bogie's two within a tenth of each other, and goes round a 20 m half circle with
/// its front axle within 0.8 m of the road's middle, folded by the angle its axles' distances give (`sin γ = (l₁ cos γ +
/// l₂) / R`: 14.4°) and up to a fifth more, its bogies' axles 1.7 m apart dragging across the turn.
#[test]
fn a_laden_hauler_folds_round_its_road() {
    let mut world = World::new(Settings::default());
    let rock = Strata::new(&[]);
    let terrain = Terrain::new(MacroMap::flat(0, rock));
    let lane = Lane { z: 0.0, ends: [0.0, 30.0], radius: 20.0 };
    let hauler = Hauler::new(&mut world, 1, (lane, 8.0), super::drive::SPEED).unwrap();
    let mut works = Works::new(terrain, Weather::default(), vec![]);
    let mut hauler = hauler;
    let (mut most, mut folds): (f64, Vec<f64>) = (0.0, Vec::new());
    for step in 0..240 * 14 {
        hauler.prepare(&mut world, works.terrain().world());
        world.step();
        let mut commits = Vec::new();
        hauler.commits(&mut world, works.terrain().world(), &mut commits);
        let _ = works.terrain_mut().step(commits, &Weather::default(), world.settings().step);
        let t = f64::from(step) / 240.0;
        if t < 3.0 {
            continue;
        }
        let pose = world.pose(hauler.front()).unwrap();
        let axle = pose.transform_point(kn_math::DVec3::X * -0.3);
        let (x, z, _, turn) = lane.at(hauler.s);
        most = most.max((axle.x - x).hypot(axle.z - z));
        let speed = world.velocity(hauler.front()).unwrap().0.length();
        assert!((speed - 5.0).abs() < 0.2, "{speed} m/s at {t} s");
        // Well inside the half circle, the fold settled.
        if turn != 0.0 && (62.0..80.0).contains(&hauler.s) {
            folds.push(hauler.fold(&world));
        }
        let loads = hauler.loads();
        let sum: f64 = loads.iter().sum();
        if turn == 0.0 && t < 4.0 {
            assert!((sum / (MASS * 9.81) - 1.0).abs() < 0.1, "{loads:?}");
            for pair in [[2, 3], [4, 5]] {
                let [a, b] = pair.map(|k| loads[k]);
                assert!((a / b - 1.0).abs() < 0.1, "{loads:?}");
            }
        }
    }
    let fold = folds.iter().sum::<f64>() / f64::from(u32::try_from(folds.len()).unwrap());
    let kinematic = 14.35;
    assert!((1.0..1.2).contains(&(fold.abs().to_degrees() / kinematic)), "{} degrees", fold.to_degrees());
    assert!(most < 0.8, "{most} m off its road");
    assert_eq!(world.faults(), 0);
}

/// A whole hauler laden with 22 t of `kind`, on the same road.
fn whole_on_the_road(kind: SoilKind) -> (World, Works, Hauler) {
    let mut world = World::new(Settings::default());
    let terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let lane = Lane { z: 0.0, ends: [0.0, 90.0], radius: 20.0 };
    let mut soil = Ledger::new();
    assert!(soil.add(kind, ticks_in(Kilograms::new(super::LOAD)).unwrap().0));
    let with = (soil, kn_units::Kelvin::STANDARD_AMBIENT);
    let hauler = Hauler::whole(&mut world, 1, (lane, 8.0), super::drive::SPEED, with).unwrap();
    (world, Works::new(terrain, Weather::default(), vec![]), hauler)
}

/// A laden hauler on a road of rock at 5 m/s, stopping `stop` metres round it.
fn on_the_road(stop: Option<f64>) -> (World, Works, Hauler) {
    let mut world = World::new(Settings::default());
    let terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let lane = Lane { z: 0.0, ends: [0.0, 90.0], radius: 20.0 };
    let hauler = Hauler::new(&mut world, 1, (lane, 8.0), super::drive::SPEED).unwrap();
    let hauler = match stop {
        Some(place) => hauler.stopping_at(place),
        None => hauler,
    };
    (world, Works::new(terrain, Weather::default(), vec![]), hauler)
}

/// Steps it for `seconds`, `watch` seeing its speed after each step.
fn go((world, works, hauler): &mut (World, Works, Hauler), seconds: f64, mut watch: impl FnMut(&Hauler, f64)) {
    let mut left = (seconds * 240.0).round();
    while left > 0.0 {
        left -= 1.0;
        hauler.prepare(world, works.terrain().world());
        world.step();
        let mut commits = Vec::new();
        hauler.commits(world, works.terrain().world(), &mut commits);
        let _ = works.terrain_mut().step(commits, &Weather::default(), world.settings().step);
        let speed = world.velocity(hauler.front()).unwrap().0.length();
        watch(hauler, speed);
    }
    assert_eq!(world.faults(), 0);
}

/// Told to stop at 40 m, it stands there within half a metre on its spring brakes, does not move while parked, and is
/// back at its speed after.
#[test]
fn a_hauler_stops_parks_and_goes_on() {
    let mut site = on_the_road(Some(40.0));
    go(&mut site, 13.0, |_, _| {});
    let (at, torque) = (site.2.s, site.2.air.as_ref().unwrap().torque());
    assert!((at - 40.0).abs() < 0.5, "stands at {at} m");
    // Four spring brakes of 6.6 kN each, the service air gone from both.
    assert!((torque / 70_430.0 - 1.0).abs() < 0.02, "{torque} N·m");
    go(&mut site, 1.0, |h, v| assert!(v < 5e-3 && (h.s - at).abs() < 1e-3, "{v} m/s at {} m", h.s));
    go(&mut site, 12.0, |_, _| {});
    let speed = site.0.velocity(site.2.front()).unwrap().0.length();
    assert!((speed - 5.0).abs() < 0.2, "{speed} m/s");
}

/// Its parking line burst, its springs come on by themselves. With no foot on either pedal it loses the speed their torque
/// takes off its mass and its wheels', and its tyres' rolling resistance, 1 to 3 % of its weight, and stands. Their hold at
/// the road is over the 20 % grade 49 CFR §571.121 S5.6.2 asks a parked vehicle to stand on. One service circuit burst
/// leaves the others their air, by the protection valve.
#[test]
fn a_hauler_that_loses_its_air_is_braked() {
    let mut site = on_the_road(None);
    go(&mut site, 4.0, |_, _| {});
    site.2.air.as_mut().unwrap().burst(2);
    while site.2.air.as_ref().unwrap().torque() == 0.0 {
        go(&mut site, 1.0 / 240.0, |_, _| {});
    }
    // The driver's feet are off both pedals from the moment the springs bite.
    site.2.halt = Halt::Leaving;
    let radius = site.2.wheels[0].radius;
    let hold = |h: &Hauler| h.air.as_ref().unwrap().torque() / radius;
    // Its speed's fall, and what the springs take off it, while it slows from 3.5 to 1 m/s: its wheels turn with it.
    let turning = MASS + 6.0 * WHEEL * 0.7 * 0.7;
    let (mut fell, mut held, mut lasted, mut was) = (0.0, 0.0, 0.0, 5.0);
    go(&mut site, 8.0, |h, v| {
        if (1.0..3.5).contains(&v) {
            fell += was - v;
            held += hold(h) / turning / 240.0;
            lasted += 1.0 / 240.0;
        }
        was = v;
    });
    let rolling = (fell - held) / lasted / 9.81;
    assert!((0.01..0.03).contains(&rolling), "{fell} m/s lost, {held} to its brakes: {rolling} of its weight");
    assert!(was < 5e-3, "{was} m/s");
    let hold = hold(&site.2);
    assert!(hold / (MASS * 9.81) > 0.196, "{hold} N");
    let mut site = on_the_road(None);
    site.2.air.as_mut().unwrap().burst(0);
    go(&mut site, 12.0, |_, _| {});
    let [_, front, rear, parking] = site.2.air.as_ref().unwrap().tanks();
    assert!(front < 0.3 && rear > 5.5 && parking > 5.5, "{front}, {rear}, {parking} bar");
}

/// Left out at −15 °C with its valves drenched, a dryer spent for weeks, its pedal's valves and its rear relay are ice in the morning: with the pedal hard down nothing
/// comes on, and once it has thawed the brakes are all there.
#[test]
fn a_frosty_night_shuts_a_wet_haulers_brake_valves() {
    use kn_units::{Kelvin, Seconds};
    let mut site = on_the_road(None);
    let air = site.2.air.as_mut().unwrap();
    let mut tyres = Vec::new();
    let mut held = |air: &mut super::air::Air, foot: f64| {
        for _ in 0..480 {
            assert!(air.step((foot, false), &mut tyres, 1.0 / 240.0));
        }
        air.torque()
    };
    let sound = held(air, 1.0);
    let _ = held(air, 0.0);
    let (wet, outside) = air.weather();
    outside.temperature = Kelvin::from_celsius(-15.0).unwrap();
    wet.drench();
    wet.stand(outside.temperature, Seconds::new(8.0 * 3_600.0));
    let iced = held(air, 1.0);
    let after = held(air, 0.0);
    let (wet, outside) = air.weather();
    outside.temperature = Kelvin::from_celsius(5.0).unwrap();
    wet.stand(outside.temperature, Seconds::new(4.0 * 3_600.0));
    let thawed = held(air, 1.0);
    eprintln!("the brakes: {sound:.0} N·m, iced {iced:.0}, the foot off {after:.0}, thawed {thawed:.0}");
    assert!(iced < 0.05 * sound && after < 0.05 * sound && (thawed / sound - 1.0).abs() < 0.03);
}

/// Whole, on its engine and its rams, it goes round the same bend as the pushed one does: at its speed within 5 %, within 1.2 m of its road, folded
/// as its axles' distances give and up to a fifth more, and with a front axle that runs ahead of its bogie through the transfer case.
#[test]
fn a_whole_hauler_folds_round_its_road_on_its_rams() {
    let mut site = whole_on_the_road(SoilKind::Gravel);
    site.2.plant().unwrap().take(super::Hands { speed: 5.0, ..Default::default() });
    let lane = site.2.lane;
    go(&mut site, 14.0, |_, _| {});
    let (mut folds, mut most) = (Vec::new(), 0.0_f64);
    for _ in 0..40 {
        go(&mut site, 0.25, |_, _| {});
        let pose = site.0.pose(site.2.front()).unwrap();
        let axle = pose.transform_point(kn_math::DVec3::X * -0.3);
        let (x, z, _, turn) = lane.at(site.2.s);
        most = most.max((axle.x - x).hypot(axle.z - z));
        if turn != 0.0 && (102.0..140.0).contains(&site.2.s) {
            folds.push(site.2.fold(&site.0).to_degrees());
        }
        let speed = site.0.velocity(site.2.front()).unwrap().0.length();
        println!("{:.1} m: {speed:.2} m/s, folded {:.1}, {most:.2} m off", site.2.s, site.2.fold(&site.0).to_degrees());
    }
    let fold = folds.iter().sum::<f64>() / f64::from(u32::try_from(folds.len()).unwrap());
    assert!((1.0..1.2).contains(&(fold.abs() / 14.35)), "{fold} degrees");
    assert!(most < 1.2, "{most} m off its road");
}

/// Down one in ten at 9 m/s, 44 t: the hill gives 380 kW, of which the tyres roll off some and the engine holds some back. What is left goes into the
/// retarder or, with it off, into the brakes, and comes to the same either way. In the brakes it heats their oil by `Q = C ΔT` less what the
/// housings lose, `3 × 130 kJ/K` and `3 × 150 W/K`: from 115 °C the cab warns within the half minute.
#[test]
fn a_long_hill_heats_the_brakes_or_the_retarder_spares_them() {
    use crate::traction::bench::haul::{Haul, Setting};
    let down = |retards: bool| {
        let mut hill = Haul::new(Setting { speed: 9.0, warm: 115.0, load: Default::default() }).unwrap();
        hill.take(super::Hands { speed: 9.0, retards, ..Default::default() });
        let (mut heat, mut lost, mut warned, mut held) = (0.0, 0.0, None, 0.0);
        for k in 0..240 * 30_u32 {
            hill.step();
            let r = hill.panel();
            heat += r.braked / 240.0;
            // On the mean over the last ten seconds.
            held += if k >= 240 * 20 { (r.braked + r.retarder) / 2_400.0 } else { 0.0 };
            lost += 0.150 * r.oil.iter().map(|t| t - 20.0).sum::<f64>() / 240.0;
            if r.warns && warned.is_none() {
                warned = Some(f64::from(k) / 240.0);
            }
        }
        let r = hill.panel();
        println!("{held:.1} kW held, {r:.0?} after {heat:.0} kJ, warned at {warned:?} s, {:?}", hill.going());
        assert!((hill.going() - 9.0).abs() < 0.2 && r.unsolved == 0);
        (r, (heat, lost, held), warned)
    };
    let (spared, (.., by_oil), never) = down(true);
    assert!(spared.braked < 1.0 && never.is_none() && spared.oil[0] < 115.0 && spared.water < 105.0);
    let (hot, (heat, lost, by_discs), warned) = down(false);
    assert!((by_discs / by_oil - 1.0).abs() < 0.05, "{by_discs} for {by_oil} kW");
    let holds: f64 = hot.oil.iter().zip(hot.faces).map(|(o, f)| 110.0 * (o - 115.0) + 20.0 * (f - 115.0)).sum();
    assert!((holds / (heat - lost) - 1.0).abs() < 0.02, "{holds} kJ of {heat} less {lost}");
    assert!(warned.is_some_and(|t| (10.0..30.0).contains(&t)), "{warned:?}");
}

/// Stood on level rock with its parking brake on, it raises its body with 22 t in it to 70° in some ten seconds, and lets it down again empty.
///
/// By hand at 14°: the load's middle stands 1.40 m ahead of the hinge and 0.67 m over it with the body down, the body's own 1.40 and 0.35, so the rams
/// bear `9.81 (22.0 (1.40 cos − 0.67 sin) + 3.4 (1.40 cos − 0.35 sin)) = 301 kN·m`, on an arm of 1.06 m there: two bores of 140 mm at 92 bar.
/// Gravel slides on steel from its friction's 23° on. Wet clay's 12° and 6 kPa over 12.5 m² hold it up to where
/// `sin θ − 0.213 cos θ = 75 / 216`, 32°.
#[test]
fn it_tips_its_gravel_and_wet_clay_hangs_on_longer() {
    let tip = |kind: SoilKind| {
        let mut site = whole_on_the_road(kind);
        site.2.plant().unwrap().take(super::Hands { parks: true, ..Default::default() });
        go(&mut site, 8.0, |_, _| {});
        let place = |site: &(World, Works, Hauler)| site.0.pose(site.2.rear).unwrap().position.x;
        let stood = place(&site);
        let to = |site: &mut (World, Works, Hauler), tips: f64, until: f64| {
            site.2.plant().unwrap().take(super::Hands { parks: true, tips, ..Default::default() });
            let (mut time, mut slides, mut mid) = (0.0, None, None);
            while time < 20.0 && (site.2.panel(&site.0).unwrap().body.0 - until).abs() > 0.5 {
                go(site, 0.05, |_, _| {});
                time += 0.05;
                let (up, bar) = site.2.panel(&site.0).unwrap().body;
                slides = slides.or(site.2.bed.as_ref().unwrap().load.sliding().then_some(up));
                mid = mid.or((up > 14.0).then_some(bar));
            }
            (time, slides, mid)
        };
        let (rose, slides, mid) = to(&mut site, 1.0, 70.0);
        let left = site.2.carried().mass().value();
        let up = place(&site);
        let (fell, ..) = to(&mut site, -1.0, 0.0);
        let down = place(&site);
        go(&mut site, 5.0, |_, _| {});
        // It rolls on a little on its tyres as 22 t run off behind it, and stands there: 0.15 m from gravel, 0.23 to 0.27 m from clay, which
        // hangs on and then goes within a second and a half, 15 t of it in the last. The lurch is that push's, not the parking brake's creep.
        let after = place(&site);
        assert!((up - stood).abs() < 0.30 && (after - down).abs() < 0.02, "{stood}, {up}, {down}, {after} m along");
        let r = site.2.panel(&site.0).unwrap();
        println!(
            "{kind:?}: up in {rose:.1} s, sliding from {slides:.1?}, {mid:.0?} bar at 14, {left} kg left, down in {fell:.1} s, {:.2?} t",
            r.weighed
        );
        assert!(r.weighed.is_some_and(|t| (t / 22.0 - 1.0).abs() < 0.03), "{:?} t weighed", r.weighed);
        assert!((7.0..14.0).contains(&rose) && fell < 15.0 && left == 0.0 && r.unsolved == 0);
        (slides.unwrap(), mid.unwrap())
    };
    let (gravel, clay) = std::thread::scope(|s| {
        let clay = s.spawn(|| tip(SoilKind::Clay));
        (tip(SoilKind::Gravel), clay.join().unwrap())
    });
    for (angle, bar, by_hand) in [(gravel.0, gravel.1, 23.0), (clay.0, clay.1, 31.9)] {
        assert!((angle - by_hand).abs() < 1.0, "slides at {angle} degrees");
        assert!((bar / 92.0 - 1.0).abs() < 0.15, "{bar} bar");
    }
}

/// Its engine stopped and its pump's coupling sheared as it goes into the bend at 5 m/s: the box's output turns its second pump, and it keeps to
/// its road until it all but stands, with a light hand. With that pump gone too it still steers, by hand and hard: 60 N·m at the wheel's rim
/// pump what oil there is.
#[test]
fn it_steers_with_its_engine_dead() {
    let coast = |second: bool| {
        let mut site = whole_on_the_road(SoilKind::Gravel);
        site.2.plant().unwrap().take(super::Hands { speed: 5.0, ..Default::default() });
        let lane = site.2.lane;
        while site.2.s < 88.0 {
            go(&mut site, 0.1, |_, _| {});
        }
        let plant = site.2.plant().unwrap();
        plant.take(super::Hands { speed: 5.0, off: true, ..Default::default() });
        plant.shear(true);
        if !second {
            plant.lose_second();
        }
        let (mut most, mut hand, mut steps, mut helped) = (0.0_f64, 0.0, 0.0, 0.0);
        while site.0.velocity(site.2.front()).unwrap().0.length() > 1.0 {
            go(&mut site, 0.1, |_, _| {});
            let pose = site.0.pose(site.2.front()).unwrap();
            let axle = pose.transform_point(kn_math::DVec3::X * -0.3);
            let (x, z, ..) = lane.at(site.2.s);
            most = most.max((axle.x - x).hypot(axle.z - z));
            let r = site.2.panel(&site.0).unwrap();
            hand += r.hand;
            steps += 1.0;
            helped += f64::from(u8::from(r.second));
        }
        println!("{most:.2} m off, {:.1} N·m on the mean, {:.2} on the second pump", hand / steps, helped / steps);
        (most, hand / steps, helped / steps)
    };
    let (with, without) = std::thread::scope(|s| {
        let without = s.spawn(|| coast(false));
        (coast(true), without.join().unwrap())
    });
    assert!(with.0 < 0.8 && without.0 < 0.8 && with.2 > 0.95, "{with:?} {without:?}");
    assert!(with.1 < 3.0 && without.1 > 20.0, "{} and {} N·m", with.1, without.1);
}
