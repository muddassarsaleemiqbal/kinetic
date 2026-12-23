use kn_math::DVec3;
use kn_terrain::{Commit, Edit, Terrain, Weather, sample};
use kn_terrain_contact::{ContactOwner, MAX_SAMPLES, PatchQuery, PatchSample};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, PatchKey, Strata};
use kn_units::{Meters, Seconds};
use kn_water_surface::{Lake, Tide, Water};

use super::soak;

const DT: Seconds = Seconds::new(1.0 / 240.0);
/// 40 µm units in a metre.
const METRE: i64 = 25_000;

fn water<'a>(tide: Tide, sea: f64, lakes: &'a [Lake]) -> Water<'a> {
    Water {
        sea_level: Meters::new(sea),
        tide,
        ocean: None,
        current: DVec3::ZERO,
        coast: None,
        inlets: &[],
        lakes,
        rivers: &[],
    }
}

/// Runs `seconds` of dry weather with `water` over the ground.
fn run(terrain: &mut Terrain, water: &Water<'_>, start: f64, seconds: u32) {
    for step in 0..240 * seconds {
        let _ = soak(terrain, water, Seconds::new(start + f64::from(step) * DT.value()));
        let _ = terrain.step(Vec::new(), &Weather::default(), DT);
    }
}

/// What a sole 0.2 m wide and 0.3 m long finds where it stands.
fn under_a_sole(terrain: &Terrain) -> PatchSample {
    let zero = Meters::ZERO;
    let query = PatchQuery {
        owner: ContactOwner::default(),
        sub_id: 0,
        centre: [zero; 3],
        forward: [1.0, 0.0, 0.0],
        right: [0.0, 0.0, 1.0],
        length: Meters::new(0.3),
        width: Meters::new(0.2),
        grouser_height: zero,
        sample_offsets: [(zero, zero); MAX_SAMPLES],
        sample_count: 1,
    };
    sample(terrain.world(), &query)
}

/// A spring tide of 1 m, out at first, comes in over a sand flat 0.4 m above the mean sea. Under it the sand has lost the
/// pull of the damp between its grains and 0.377 of its weight, so a sole 0.2 m by 0.3 m bears on
/// `½ γ' B N_γ s_γ` = ½ · 11,603 N/m³ · 0.2 m · 25.99 · 0.733 = 22.1 kPa (Vesić; Das 2010, §3.6), and stands in 0.6 m.
#[test]
fn the_tide_softens_a_sand_flat() {
    let ground = MacroMap::flat(400, Strata::new(&[(SoilKind::Sand, 5 * METRE)]));
    let mut flat = Terrain::new(ground);
    flat.make(PatchKey::of(CellPos::new(0, 0)));
    let tide = Tide { m2: (Meters::new(1.0), core::f64::consts::PI), ..Tide::default() };
    let sea = water(tide, 0.0, &[]);
    run(&mut flat, &sea, 0.0, 2);
    let dry = under_a_sole(&flat);
    assert!(dry.water_depth.value() < 1e-3 && dry.bearing.ultimate.value() > 60e3, "{dry:?}");
    let high = 0.5 * 12.420_601_2 * 3600.0;
    run(&mut flat, &sea, high, 2);
    let wet = under_a_sole(&flat);
    assert!((wet.water_depth.value() - 0.6).abs() < 2e-3, "{wet:?}");
    assert!((wet.bearing.ultimate.value() / 22.1e3 - 1.0).abs() < 0.01, "{wet:?}");
}

/// The bank that has caved off the walls of a canal 1 m deep in loam, in ticks, after three seconds with its water at the
/// first level and three more at each one after it.
fn caved(levels: &[f64]) -> u64 {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * METRE)])));
    let cells = (-8..8).flat_map(|z| (0..12).map(move |x| CellPos::new(x, z)));
    let cuts = cells.map(|cell| Commit { body: 0, sub: 0, edit: Edit::Cut { cell, units: 25_000 } }).collect();
    let _ = terrain.step(cuts, &Weather::default(), DT);
    for &surface in levels {
        let outline = vec![[-0.5, -1.5], [2.0, -1.5], [2.0, 1.5], [-0.5, 1.5]];
        let lake = [Lake { outline, surface: Meters::new(surface) }];
        run(&mut terrain, &water(Tide::default(), -100.0, &lake), 0.0, 3);
    }
    terrain.world().total().total()
}

/// Culmann's upright bank, `4c/γ tan(45° + φ/2)` (Das 2010, §10), in this loam of 5 kPa and 28°: 1.94 m dry; 1.06 m with the
/// water that softened it to Wong's 1.38 kPa and 38° holding it up; 0.55 m soaked through once that is let out. A canal 1 m deep stands dry,
/// stands full, and caves when it is drained.
#[test]
fn a_canals_walls_cave_when_it_is_drained() {
    let (dry, full) = (-1.7, -0.05);
    assert_eq!((caved(&[dry, dry]), caved(&[full, full])), (0, 0));
    assert!(caved(&[full, dry]) > 0);
}

/// Under the sea the ground a save brings back goes on as the one it was saved from.
#[test]
fn a_restored_canal_goes_on_as_the_saved_one() {
    let ground = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * METRE)]));
    let mut a = Terrain::new(ground.clone());
    a.make(PatchKey::of(CellPos::new(0, 0)));
    let sea = water(Tide::default(), 0.5, &[]);
    run(&mut a, &sea, 0.0, 1);
    let mut b = Terrain::restore(ground, &a.save().unwrap()).unwrap();
    assert!(a == b);
    run(&mut a, &sea, 1.0, 1);
    run(&mut b, &sea, 1.0, 1);
    assert!(a == b);
}
