//! The harrow over a field, and with a stone in it.

use kn_physics::Settings;
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, Strata, UNIT};
use kn_units::Seconds;

use super::super::tillage;
use super::*;

fn field(works: Works) -> (World, Terrain, Harrow) {
    on(works, (SoilKind::Loam, 0))
}

fn on(works: Works, (kind, moisture): (SoilKind, u8)) -> (World, Terrain, Harrow) {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 50_000)])).with_moisture(moisture));
    tillage::press_grounds(&mut terrain, &[([0.0, 16.0], [0.0, 5.0])], 100e3);
    let harrow = Harrow::new(&mut world, 1, works, (2.5, 5.0, 13.0)).unwrap();
    (world, terrain, harrow)
}

/// Runs it `seconds` more over `terrain`.
fn run(world: &mut World, terrain: &mut Terrain, h: &mut Harrow, seconds: f64) {
    let mut left = seconds;
    while left > 0.0 {
        left -= 1.0 / 240.0;
        h.prepare(world, terrain.world());
        world.step();
        let mut out = Vec::new();
        h.commits(world, terrain.world(), &mut out);
        let _ = terrain.step(out, &Weather::default(), Seconds::new(1.0 / 240.0));
        for (id, mut cut) in terrain.take_cut() {
            assert!(h.fill(world, id, &mut cut));
        }
    }
}

/// At 6 km/h and 285 rpm its roller holds it within 1.5 cm of the 10 cm its pins are set to. Balsari and others' harrow took 33.7 kW there, 11 of that to pull it, so some 22 on its PTO; this one within a quarter.
/// Behind it the ground lies at the height it was, broken into fill that the roller has pressed.
#[test]
fn it_works_as_deep_as_its_roller_lets_it() {
    let (mut world, mut terrain, mut h) = field(Works::default());
    run(&mut world, &mut terrain, &mut h, 5.0);
    let r = h.reading();
    println!("{r:?}\n{}", h.describe());
    assert!((r.depth - 0.10).abs() < 0.015 && !r.slips);
    assert!((1e-3 * r.rotors.2 / 22.0 - 1.0).abs() < 0.25);
    // The roller goes round as the ground goes by.
    let (_, rate) = h.angle(&world, h.axle);
    assert!((rate.abs() * ROLLER.1 / r.along.1 - 1.0).abs() < 0.02);
    // Every rotor against the last.
    let turning = |b: BodyId| world.velocity(b).unwrap().1.y;
    let rates: Vec<f64> = world.bodies().filter(|&b| world.parts(b).is_some()).map(turning).collect();
    assert!(rates.len() == 12 && rates.windows(2).all(|w| (w[0] + w[1]).abs() < 1e-6 && w[0].abs() > 29.0));
    let ground = terrain.world();
    let cell = CellPos::under(Meters::new(world.pose(h.roller).unwrap().position.x - 1.0), Meters::new(2.5));
    let up = f64::from(i32::try_from(ground.solid_units(cell)).unwrap()) * UNIT.value();
    let top = ground.fill(cell).last().copied();
    println!("behind it: {up:.4} m, {top:?}");
    assert!(up.abs() < 0.02 && top.is_some());
}

/// A stone between its tines stops them; the engine goes on through the clutch, which slips at what it is set to, and with the stone out they turn again.
#[test]
fn a_stone_makes_its_clutch_slip() {
    let (mut world, mut terrain, mut h) = field(Works::default());
    run(&mut world, &mut terrain, &mut h, 1.5);
    assert!(h.stone());
    run(&mut world, &mut terrain, &mut h, 0.5);
    let r = h.reading();
    println!("{}", h.describe());
    assert!(r.slips && r.rotors.0.abs() < 0.1 && (r.rotors.1 - SLIPS).abs() < 1.0);
    assert!(!h.stone());
    run(&mut world, &mut terrain, &mut h, 0.5);
    let r = h.reading();
    assert!(!r.slips && (r.rotors.0 / Works::default().rotors - 1.0).abs() < 0.02);
}

/// In clay with three quarters of its pores full a roller with no scrapers packs its teeth, all but `e^(-turns / 4)` of them, as a tractor's tyre does its lugs: 95 % in
/// 12 turns, 21 m. Two turns behind that, it stands still in its frame and is dragged over the clay with its load times `tan φ`. One with scrapers rolls on clean.
#[test]
fn a_roller_without_scrapers_clogs_in_wet_clay() {
    let mut ends = [true, false].map(|scraped| {
        let works = Works { scraped, speed: 3.0, ..Works::default() };
        let (mut world, mut terrain, mut h) = on(works, (SoilKind::Clay, 191));
        h.ends = 100.0;
        // The first ten turns by hand.
        let turns = core::f64::consts::TAU * 10.0;
        if !scraped {
            h.mud.turn((Meters::new(TEETH), Meters::new(ROLLER.1)), Some((SoilKind::Clay, 0.75)), (1.0, turns));
        }
        let before = h.mud.packed();
        run(&mut world, &mut terrain, &mut h, 5.0);
        println!("{before:.3} {:?}\n{}", h.reading(), h.describe());
        (h.angle(&world, h.axle).1.abs() * ROLLER.1, h.reading(), before)
    });
    let [(rolls, clean, _), (drags, clogged, before)] = &mut ends;
    assert!((*before - (1.0 - libm::exp(-2.5))).abs() < 1e-9);
    assert!((*rolls / clean.along.1 - 1.0).abs() < 0.03 && clean.clay == (0.0, 0.0));
    assert!(*drags < 0.02 && clogged.clay.0 > FULL);
    let grips = libm::tan(SoilKind::Clay.params().friction.value());
    assert!((clogged.clay.1 / (grips * clogged.roller) - 1.0).abs() < 0.1);
}
