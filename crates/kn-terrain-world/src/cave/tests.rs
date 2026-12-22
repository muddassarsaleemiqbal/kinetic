use kn_terrain_soil::{SoilKind, culmann_height};
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use crate::cave::{GRAVITY, cave_pass, stable_height};
use crate::coord::CellPos;
use crate::macro_tile::MacroMap;
use crate::patch::Depths;
use crate::relax::relax_pass;
use crate::strata::Strata;
use crate::world::World;

/// Units in a metre: 1 m / 40 µm.
pub(super) const PER_METER: i64 = 25_000;

fn gamma(kind: SoilKind) -> PascalsPerMeter {
    PascalsPerMeter::new(kind.params().bank_density.value() * GRAVITY)
}

#[test]
fn a_face_in_cohesionless_soil_holds_its_friction_angle_exactly() {
    let phi = Radians::new(33f64.to_radians());
    for run in [0.125, 0.5, 1.0] {
        let h = stable_height(Pascals::new(0.0), phi, PascalsPerMeter::new(18_000.0), Meters::new(run));
        assert!((h.value() - run * libm::tan(phi.value())).abs() < 1e-12);
    }
}

#[test]
fn a_cohesive_face_stands_at_culmanns_height_for_its_own_slope() {
    let p = SoilKind::Clay.params();
    let g = gamma(SoilKind::Clay);
    for run in [0.125, 0.5, 1.0] {
        let h = stable_height(p.cohesion, p.friction, g, Meters::new(run)).value();
        let hc = culmann_height(p.cohesion, p.friction, g, Radians::new(libm::atan2(h, run))).unwrap().value();
        assert!((h - hc).abs() < 1e-9 * hc, "run {run}: {h} vs {hc}");
    }
    // Over a run near zero the face is vertical: (4c/γ) tan(45° + φ/2) (Das 2010), 8.79 m for this clay.
    let vertical =
        4.0 * p.cohesion.value() / g.value() * libm::tan(core::f64::consts::FRAC_PI_4 + 0.5 * p.friction.value());
    let h = stable_height(p.cohesion, p.friction, g, Meters::new(1e-9)).value();
    assert!((h - vertical).abs() < 1e-6, "{h} vs {vertical}");
}

/// Ground of `kind` 5 m deep with a trench `depth` metres deep, 1 m wide, 5 m long, dug by a tool.
pub(super) fn trench(kind: SoilKind, depth: i64) -> World {
    dug(MacroMap::flat(0, Strata::new(&[(kind, 5 * PER_METER)])), depth)
}

/// [`trench`] in `ground`.
fn dug(ground: MacroMap, depth: i64) -> World {
    let mut w = World::new(ground);
    for z in -20..20 {
        for x in 0..8 {
            let c = CellPos::new(x, z);
            w.set_bank(c, i32::try_from(w.solid_units(c) - depth * PER_METER).unwrap());
        }
    }
    w
}

/// Caves and settles until quiet; returns the ticks caved.
pub(super) fn settle(w: &mut World) -> u64 {
    let mut caved = 0;
    for _ in 0..3000 {
        let c = cave_pass(w);
        let r = relax_pass(w);
        caved += c;
        if c == 0 && r == 0 && w.unstable_count() == 0 {
            return caved;
        }
    }
    panic!("never settled");
}

#[test]
fn a_trench_in_sand_caves_and_every_caved_tick_is_loose_soil() {
    let mut w = trench(SoilKind::Sand, 1);
    let caved = settle(&mut w);
    assert!(caved > 0, "a vertical 1 m face in sand stood");
    assert_eq!(w.total().total(), caved, "loose soil is not exactly the bank that failed");
    // The bank lost exactly the caved mass: units below the macro ground outside the trench, times 1900 ticks.
    let mut units = 0i64;
    for z in -40..40 {
        for x in -24..32 {
            let c = CellPos::new(x, z);
            if !((0..8).contains(&x) && (-20..20).contains(&z)) {
                units += w.original_units(c) - w.solid_units(c);
            }
        }
    }
    assert_eq!(u64::try_from(units).unwrap() * 1900, caved);
}

#[test]
fn a_one_metre_trench_in_firm_clay_stands_and_a_ten_metre_cut_caves() {
    let mut w = trench(SoilKind::Clay, 1);
    assert_eq!(settle(&mut w), 0, "firm clay (c = 28 kPa) holds a 1 m vertical face");
    let mut deep = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 20 * PER_METER)])));
    for z in -4..4 {
        for x in 0..8 {
            let c = CellPos::new(x, z);
            deep.set_bank(c, i32::try_from(deep.solid_units(c) - 10 * PER_METER).unwrap());
        }
    }
    assert!(cave_pass(&mut deep) > 0, "a 10 m vertical face stood past Culmann's 8.8 m");
}

#[test]
fn caving_gives_the_same_ground_on_one_thread_and_on_ten() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut w = trench(SoilKind::Loam, 2);
            for _ in 0..40 {
                cave_pass(&mut w);
                relax_pass(&mut w);
            }
            w
        })
    };
    assert_eq!(run(1), run(10));
}

/// A metre of loam stands by its own 5 kPa and 28°, `(4c/γ) tan(45° + φ/2)` of which is 1.94 m, and wet through, at Wong's 1.38 kPa and 38°, by 0.66 m: it
/// comes down. A shower's 0.3 m of wet over dry loam leaves it 3.9 kPa on the mean, 1.5 m, and it stands,
/// until rain that no longer soaks in runs into the cracks behind its edge: full of water they leave it 0.42 of that, 0.65 m.
#[test]
fn a_loam_trench_stands_a_shower_and_falls_in_a_downpour() {
    let loam = || MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * PER_METER)]));
    let wet = 166;
    assert_eq!(settle(&mut dug(loam(), 1)), 0);
    let mut showered = dug(loam(), 1);
    for (x, z) in (-24..32).flat_map(|x| (-44..44).map(move |z| (x, z))) {
        showered.set_ground(CellPos::new(x, z), wet, Depths::default());
    }
    assert!(showered.unstable_count() > 0);
    assert_eq!(settle(&mut showered), 0);
    for (x, z) in (-24..32).flat_map(|x| (-44..44).map(move |z| (x, z))) {
        showered.set_ground(CellPos::new(x, z), 255, Depths::default());
    }
    assert!(settle(&mut showered) > 0);
    assert!(settle(&mut dug(loam().with_moisture(wet), 1)) > 0);
}

/// Frost to its floor holds up a face in damp sand that sand alone cannot, and the thaw brings it down.
#[test]
fn a_frozen_sand_face_stands_until_it_thaws() {
    let mut w = dug(MacroMap::flat(0, Strata::new(&[(SoilKind::Sand, 5 * PER_METER)])), 1);
    let ground = |w: &mut World, depths: Depths| {
        for (x, z) in (-24..32).flat_map(|x| (-44..44).map(move |z| (x, z))) {
            w.set_ground(CellPos::new(x, z), 100, depths);
        }
    };
    ground(&mut w, Depths { frozen: 1_500_000_000, ..Depths::default() });
    assert_eq!(settle(&mut w), 0);
    ground(&mut w, Depths { frozen: 1_500_000_000, thawed: 1_200_000_000, ..Depths::default() });
    assert!(settle(&mut w) > 0);
}
