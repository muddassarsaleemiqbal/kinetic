use kn_terrain_contact::{ContactOwner, MAX_SAMPLES, PatchCommit, PatchQuery};
use kn_terrain_soil::{Bekker, SoilKind, wetted};
use kn_terrain_world::{
    CellPos, Depths, GRAVITY, MACRO_CELLS_PER_TILE, MacroCell, MacroMap, MacroTile, RegionKey, RoadFilm, Strata, World,
};
use kn_units::{Meters, MetersPerSecond, Pascals, Seconds};

use kn_math::DVec3;

use crate::{
    Ahead, Commit, Edit, Springing, Terrain, Weather, compaction_ahead, compaction_springing, crossed, ground_ahead,
    ground_points, lean, plane_rut_edits, pressed_depth, remembered_each, remembered_on, rut_edits, sample, virgin,
    virgin_pressure, within_capacity, yields_to,
};

/// Units in a metre: 1 m / 40 µm.
const PER_METER: i64 = 25_000;
const DT: Seconds = Seconds::new(1.0 / 240.0);

fn loam() -> MacroMap {
    MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * PER_METER)]))
}

/// A 0.5 m square patch centred at (0.5, y, 0.5), heading east, sampled at the centres of four cells 3 apart.
fn query(y: f64) -> PatchQuery {
    let mut sample_offsets = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
    for (o, (f, r)) in
        sample_offsets.iter_mut().zip([(-0.1875, -0.1875), (0.1875, -0.1875), (-0.1875, 0.1875), (0.1875, 0.1875)])
    {
        *o = (Meters::new(f), Meters::new(r));
    }
    PatchQuery {
        owner: ContactOwner(1),
        sub_id: 0,
        centre: [Meters::new(0.5), Meters::new(y), Meters::new(0.5)],
        forward: [1.0, 0.0, 0.0],
        right: [0.0, 0.0, 1.0],
        length: Meters::new(0.5),
        width: Meters::new(0.5),
        grouser_height: Meters::new(0.0),
        sample_offsets,
        sample_count: 4,
    }
}

fn commit(y: f64, pressure: f64) -> PatchCommit {
    let q = query(y);
    PatchCommit {
        owner: q.owner,
        sub_id: q.sub_id,
        centre: q.centre,
        forward: q.forward,
        right: q.right,
        length: q.length,
        width: q.width,
        peak_pressure: Pascals::new(pressure),
        plastic_sinkage: Meters::new(0.0),
        slip_displacement: [Meters::new(0.0); 2],
        lateral_berm_bias: 0.0,
    }
}

#[test]
fn a_patch_reads_the_plane_under_it_and_the_soil_there() {
    // A ramp falling 400 units (16 mm) a cell eastward: 16 mm in 125 mm, a slope of -0.128.
    let mut world = World::new(loam());
    for z in -8..8 {
        for x in -8..8 {
            world.set_bank(CellPos::new(x, z), i32::try_from(-400 * (x + 8)).unwrap());
        }
    }
    let s = sample(&world, &query(0.0));
    let close = |a: f64, b: f64| (a - b).abs() < 1e-12;
    // The samples sit on cells 2 and 5 (x = 0.3125 m, 0.6875 m); their mean is cell 3.5's height, -0.016 * 11.5.
    assert!(close(s.surface_height.value(), -0.184), "{:?}", s.surface_height);
    let len = 0.128f64.hypot(1.0);
    for (got, want) in s.surface_normal.iter().zip([0.128 / len, 1.0 / len, 0.0]) {
        assert!(close(*got, want), "{:?}", s.surface_normal);
    }
    // Half a cell past the front edge is cell 6, 40 mm under the mean; beside it, cell 4 at the centre, 8 mm.
    assert!(close(s.ahead_step.value(), -0.04), "{:?}", s.ahead_step);
    assert!(close(s.side_rut_left.value(), -0.008) && close(s.side_rut_right.value(), -0.008));
    // Dry loam's laws, its bank's weight (1750 kg/m³ under g) and the whole 5 m less the ramp's cut over bedrock.
    assert_eq!(s.bekker.law, wetted(SoilKind::Loam, 0.0));
    assert!(close(s.bearing.unit_weight.value(), 1750.0 * GRAVITY));
    assert!(close(s.bedrock_clearance.value(), 5.0 - 0.016 * 12.0));
    // Unpressed ground remembers nothing, so it has no settled depth.
    assert_eq!((s.bekker.preconsolidation.value(), s.bekker.deepest.value()), (0.0, 0.0));
}

#[test]
fn ground_laid_wet_is_mud_before_and_after_its_patch_is_made_and_saves_as_its_moisture() {
    // Wong's sandy loam at 22 % moisture, saturation 0.65 (`kn_terrain_soil::wetted`): 166 of 255.
    let map = || {
        let mut m = loam();
        m.set_tile(0, 0, MacroTile::filled(MacroCell { base_moisture: 166, ..MacroCell::default() }));
        m
    };
    let mut world = World::new(map());
    let wet = wetted(SoilKind::Loam, 166.0 / 255.0);
    assert_ne!(wet, wetted(SoilKind::Loam, 0.0));
    assert_eq!(sample(&world, &query(0.0)).bekker.law, wet);
    // Making the patch (a bank set to its own height) changes nothing a contact reads, and it saves as untouched.
    let cell = CellPos::new(20, 20);
    let at = i32::try_from(world.solid_units(cell)).unwrap();
    world.set_bank(cell, at);
    assert_eq!(world.moisture(CellPos::new(4, 4)), 166);
    assert_eq!(sample(&world, &query(0.0)).bekker.law, wet);
    let region = RegionKey { x: 0, z: 0 };
    let bytes = world.save_region(region).unwrap();
    let mut back = World::new(map());
    back.load_region(region, &bytes).unwrap();
    assert_eq!(back.moisture(CellPos::new(4, 4)), 166);
}

#[test]
fn a_rut_pushes_its_soil_to_the_berms_to_the_tick_and_remembers_the_load() {
    let pressure = 120e3;
    let run = |reversed: bool| {
        let mut terrain = Terrain::new(loam());
        let mut commits: Vec<Commit> = rut_edits(&commit(-0.05, pressure))
            .into_iter()
            .zip(0u32..)
            .map(|(edit, sub)| Commit { body: 1, sub, edit })
            .collect();
        assert_eq!(commits.len(), 16);
        if reversed {
            commits.reverse();
        }
        let _ = terrain.step(commits, &Weather::default(), DT);
        terrain
    };
    let terrain = run(false);
    assert_eq!(terrain, run(true));
    let world = terrain.world();
    // Sixteen cells (x, z in 2..=5) pressed 50 mm (1250 units) into bank loam of 1750 ticks a unit.
    let dug = world.dug().unwrap();
    assert_eq!(dug.ticks(SoilKind::Loam), 16 * 1250 * 1750);
    assert_eq!(world.total(), dug);
    for z in 2..=5 {
        for x in 2..=5 {
            let cell = CellPos::new(x, z);
            assert_eq!(world.solid_units(cell), -1250);
            let p = world.preconsolidation(cell).value();
            assert!((p / pressure - 1.0).abs() < 1e-6, "{p}");
        }
    }
    // The next pass reads that memory as the depth the ground has settled to under the virgin law (Bekker 1969).
    let s = sample(world, &query(-0.05));
    let law = wetted(SoilKind::Loam, 0.0);
    let want = libm::pow(pressure / (law.k_c / 0.5 + law.k_phi), 1.0 / law.n);
    let got = s.bekker.deepest.value();
    assert!((got / want - 1.0).abs() < 1e-6 / law.n, "{got} {want}");
}

#[test]
fn a_rut_splits_its_soil_by_the_berm_bias() {
    let mut c = commit(-0.01, 50e3);
    c.lateral_berm_bias = 1.0;
    for edit in rut_edits(&c) {
        if let crate::Edit::Press { berms: [left, right], right: share, .. } = edit {
            assert_eq!((left.z, right.z, share), (1, 6, u16::MAX));
        } else {
            panic!("{edit:?}");
        }
    }
}

/// TR-06's ground (`tracks.md` §8): a hillside rising 1804 units (72.16 mm) a cell eastward, `tan 30.0°`, read by a
/// track station's patch (0.5 m long, 0.6 m wide, sixteen points at the centres of its quarters) whose centre lies off
/// the cells' grid. Its virgin datum and floor lie on the hill, within a unit of the plane through its cells' centres,
/// its normal is the hill's, and a rut pressed at that floor lying on that plane presses no cell more than a unit and
/// leaves each the memory of no deeper press: the patch reads the hill and not its cells' steps, and its rut and the
/// rut's memory follow the hill (decisions §358).
#[test]
fn a_patch_on_a_hillside_reads_the_hill_and_its_rut_lies_along_it() {
    let rise: i32 = 1804;
    let mut world = World::new(loam());
    for z in -16..16 {
        for x in -16..16 {
            world.set_bank(CellPos::new(x, z), rise * i32::try_from(x).unwrap());
        }
    }
    let (length, width) = (0.5, 0.6);
    let mut q = query(0.0);
    q.centre = [Meters::new(0.31), Meters::new(0.0), Meters::new(0.2)];
    q.length = Meters::new(length);
    q.width = Meters::new(width);
    let quarters = [-0.375, -0.125, 0.125, 0.375];
    let grid = quarters.iter().flat_map(|&f| quarters.iter().map(move |&r| (f, r)));
    for (o, (f, r)) in q.sample_offsets.iter_mut().zip(grid) {
        *o = (Meters::new(f * length), Meters::new(r * width));
    }
    q.sample_count = 16;
    let found = sample(&world, &q);
    let ground = virgin(&world, &q, &found, Meters::new(width));
    let unit = 40e-6;
    let grade = f64::from(rise) * unit / 0.125;
    // The plane through the cells' centres: height `grade (x − 0.0625)`, the first cell's centre 62.5 mm east.
    let hill = grade * (0.31 - 0.0625);
    for (name, got) in [("datum", ground.datum.value()), ("floor", ground.floor.value())] {
        assert!((got - hill).abs() < unit, "{name} {got} against the hill's {hill}");
    }
    let len = grade.hypot(1.0);
    for (got, want) in ground.normal.iter().zip([-grade / len, 1.0 / len, 0.0]) {
        assert!((got - want).abs() < 1e-9, "{:?}", ground.normal);
    }
    let mut c = commit(ground.floor.value(), 50e3);
    c.centre = [Meters::new(0.31), ground.floor, Meters::new(0.2)];
    c.length = q.length;
    c.width = q.width;
    // Each cell remembers the pressure at its own depth under the datum over it: none here, a unit at most.
    let datum = (DVec3::new(0.31, ground.datum.value(), 0.2), ground.normal);
    let law = wetted(SoilKind::Loam, 0.0);
    let most = law.pressure(Meters::new(width), Meters::new(2.0 * unit)).value();
    let edits = remembered_on(&world, plane_rut_edits(&c, ground.normal), datum, Meters::new(width), Pascals::new(1e6));
    assert!(!edits.is_empty());
    for edit in edits {
        let Edit::Press { cell, floor, pressure, .. } = edit else { panic!("{edit:?}") };
        let bank = world.solid_units(cell);
        assert!(floor >= bank - 1, "cell {cell:?} pressed from {bank} to {floor}");
        assert!(pressure.value() <= most, "cell {cell:?} remembers {pressure:?}");
    }
}

/// A lift tilled 0.2 m thick whose one half a wheel has pressed 60 mm down at 800 kPa, packing some of its soil and pushing the rest out: that half
/// remembers a depth that would have it stand far over where it was laid, but it lay level with the other half, and the ground a contact rests on
/// across the step does not rise onto the part pressed down (decisions §1123).
#[test]
fn fill_lay_as_high_as_it_was_laid() {
    let mut world = World::new(loam());
    let ticks = 5_000 * 1_400;
    for z in 0..8 {
        for x in 0..8 {
            let cell = CellPos::new(x, z);
            world.deposit_wide(cell, SoilKind::Loam, ticks);
            world.till(cell);
            assert_eq!(world.solid_units(cell), 5_000);
            if x >= 4 {
                let out = world.press(cell, 3_500, (Pascals::new(800e3), Meters::new(0.5)));
                assert!(world.solid_units(cell) == 3_500 && out.iter().sum::<u64>() > 0, "{out:?}");
            }
        }
    }
    let (q, width) = (query(0.18), Meters::new(0.5));
    let found = sample(&world, &q);
    for g in ground_points(&world, &q, &found, width) {
        let over = if g.at.x > 0.0 { g.datum.value() - 0.2 } else { 0.0 };
        assert!((g.lay.value() - 0.2).abs() < 80e-6 && over >= 0.0, "{g:?}");
    }
    let [along, up, across] = virgin(&world, &q, &found, width).normal;
    assert!(along.abs() < 1e-3 && up > 0.999 && across.abs() < 1e-3, "{along} {up} {across}");
}

/// A footing stood in a rut 0.1 m deep carries more than one on the surface: the soil beside it is a surcharge
/// `q = γ D` its failure wedges must lift (Terzaghi, *Theoretical Soil Mechanics*, 1943; Vesić 1973; Das, *Principles
/// of Foundation Engineering*, 7th ed., 2010, ch. 3). By hand, for the 0.5 m square patch: `q_u(D) = q_u(0) + γ D N_q
/// s_q`, `N_q = e^(π tan φ) tan²(45° + φ / 2)` and `s_q = 1 + tan φ` for a square (De Beer 1970). On the surface,
/// and where the rut's lower wall stands under the floor, the depth is none.
#[test]
fn a_footing_in_its_rut_carries_the_weight_of_the_soil_beside_it() {
    let mut world = World::new(loam());
    let on_top = sample(&world, &query(0.0)).bearing.ultimate.value();
    // The rut: the sixteen cells under the patch, x and z in 2..=5, lowered 2500 units (0.1 m).
    for z in 2..=5 {
        for x in 2..=5 {
            world.set_bank(CellPos::new(x, z), -2500);
        }
    }
    let s = sample(&world, &query(-0.1));
    assert!((s.side_rut_left.value() - 0.1).abs() < 1e-12 && (s.side_rut_right.value() - 0.1).abs() < 1e-12);
    let soil = SoilKind::Loam.params();
    let t = libm::tan(soil.friction.value());
    let n_q = libm::exp(std::f64::consts::PI * t)
        * libm::pow(libm::tan(std::f64::consts::FRAC_PI_4 + 0.5 * soil.friction.value()), 2.0);
    let want = on_top + soil.bank_density.value() * GRAVITY * 0.1 * n_q * (1.0 + t);
    let got = s.bearing.embedded.value();
    assert!((got - want).abs() < 1e-6 * want, "q_u in the rut {got} against {want} by hand, {on_top} on top");
    assert!((s.bearing.ultimate.value() - on_top).abs() < 1e-9 * on_top, "the surface's q_u moved");
}

/// The weather's road film (`kn-couple-weather`) lies on hard ground only: on bare rock the sample carries its
/// 0.5 mm of water and 1 mm of ice, on loam neither; its −5 °C skin reaches both. Exact.
#[test]
fn the_weathers_film_lies_on_hard_ground_only() {
    let film = kn_terrain_world::RoadFilm { water_nm: 500_000, ice_nm: 1_000_000, temperature_ck: 26_815 };
    for (ground, hard) in [(MacroMap::flat(0, Strata::new(&[])), true), (loam(), false)] {
        let mut world = World::new(ground);
        let cell = CellPos::new(4, 4);
        world.set_bank(cell, 0);
        world.patch_mut(kn_terrain_world::PatchKey::of(cell)).unwrap().set_road(film);
        let s = sample(&world, &query(0.0));
        let (water, ice) = if hard { (0.0005, 0.001) } else { (0.0, 0.0) };
        assert_eq!((s.water_depth.value(), s.ice_film.value()), (water, ice), "hard {hard}");
        assert!((s.surface_temp.value() - 268.15).abs() < 1e-9);
    }
}

/// The ground's slope along a direction is only what its cells show there. Points read from one row of cells across
/// a patch, their centres a millimetre apart along it (a patch one cell long read at a slant), show no slope along it,
/// and their slope across, 0.2, is the cells' own. Fitted in least squares through them anyway, the half of them 0.05
/// m higher read as a slope of 50 along the patch: a tyre's ground stood nearly on end, and its rut was pressed 2.6 m
/// deep (scene C4).
#[test]
fn points_in_one_row_of_cells_show_no_slope_along_it() {
    let points: Vec<(f64, f64, f64)> = [-0.1875, -0.0625, 0.0625, 0.1875]
        .into_iter()
        .flat_map(|r| [(0.0, r, 0.2 * r), (0.001, r, 0.2 * r + 0.05)])
        .collect();
    let (along, across) = super::sample::slopes(&points);
    assert!(along.abs() < 1e-9, "along {along}");
    assert!((across - 0.2).abs() < 1e-9, "across {across}");
}

/// Loam pressed to 200 kPa, a field's traffic, is pressed again 0.3 m down by a contact that did not carry its
/// ground's bearing capacity: Bekker's virgin curve reaches no deeper under that capacity, so the press stops there and
/// each cell's virgin datum, its bank plus the depth its memory holds, stays where it was. Pressed all the way, the
/// bank fell 0.3 m with its memory capped at the capacity, its datum 0.23 m with it, and a tyre read its own rut as
/// sunk ground and pressed on down into it (C4, #143).
#[test]
#[expect(clippy::as_conversions, reason = "unit counts as metres in a test")]
fn a_press_short_of_the_soils_capacity_leaves_its_virgin_datum_where_it_was() {
    let mut terrain = Terrain::new(loam());
    let (width, field) = (Meters::new(0.5), 200e3);
    let law = wetted(SoilKind::Loam, 0.0);
    let depth = law.sinkage(width, Pascals::new(field)).value();
    let commits = |edits: Vec<Edit>| edits.into_iter().zip(0u32..).map(|(edit, sub)| Commit { body: 1, sub, edit });
    let _ = terrain.step(commits(rut_edits(&commit(-depth, field))).collect(), &Weather::default(), DT);
    let datum = |world: &World, cell| {
        world.solid_units(cell) as f64 / PER_METER as f64 + pressed_depth(world, cell, width).value()
    };
    let cells: Vec<CellPos> = (2..=5).flat_map(|z| (2..=5).map(move |x| CellPos::new(x, z))).collect();
    let before: Vec<f64> = cells.iter().map(|&c| datum(terrain.world(), c)).collect();
    let most = sample(terrain.world(), &query(-depth)).bearing.ultimate;
    let edits = remembered_each(terrain.world(), rut_edits(&commit(-0.3, 0.0)), width, most);
    let edits = within_capacity(terrain.world(), edits, width, most);
    let _ = terrain.step(commits(edits).collect(), &Weather::default(), DT);
    let reach = law.sinkage(width, most).value();
    for (&cell, was) in cells.iter().zip(before) {
        let now = datum(terrain.world(), cell);
        assert!((now - was).abs() < 2.0 / PER_METER as f64, "{cell:?}: datum {was} became {now}");
        let bank = terrain.world().solid_units(cell) as f64 / PER_METER as f64;
        assert!(bank > was - reach - 2.0 / PER_METER as f64, "{cell:?}: bank {bank} under {}", was - reach);
    }
}

/// 15 cm of snow on loam, pressed 5 cm into the loam: each layer is met from its own top (`docs/decisions.md` §518).
#[test]
fn ground_in_layers_is_pressed_layer_by_layer() {
    let map = MacroMap::flat(0, Strata::new(&[(SoilKind::Snow, 3_750), (SoilKind::Loam, 5 * PER_METER)]));
    let (cell, width) = (CellPos::new(3, 3), Meters::new(0.25));
    let (snow, loam) = (wetted(SoilKind::Snow, 0.0), wetted(SoilKind::Loam, 0.0));
    let mut terrain = Terrain::new(map);
    let close = |a: f64, b: f64, by: f64| assert!((a - b).abs() <= by * b.abs(), "{a} against {b}");
    let met: Vec<(f64, f64)> = crossed(terrain.world(), cell, 0.0, -0.2).map(|c| (c.top, c.bottom)).collect();
    assert_eq!(met.len(), 2);
    for (got, want) in met.iter().zip([(0.0, 0.15), (0.15, 0.2)]) {
        assert!((got.0 - want.0).abs() < 1e-9 && (got.1 - want.1).abs() < 1e-9, "{met:?}");
    }
    // 5 cm into the loam the loam's own 5 cm bears, not 20 cm of it; and that pressure presses the ground there.
    let five = loam.pressure(width, Meters::new(0.05));
    close(virgin_pressure(terrain.world(), cell, (0.0, -0.2), width).value(), five.value(), 1e-9);
    close(yields_to(terrain.world(), cell, 0.0, width, five), -0.2, 1e-9);
    // The work of pressing it: the snow's whole 15 cm and the loam's 5 (Bekker 1956; Wong 2008, eq. 2.49).
    let work =
        |law: kn_terrain_soil::Bekker, z: f64| 0.25 * law.modulus(width) * libm::pow(z, law.n + 1.0) / (law.n + 1.0);
    let ahead = (DVec3::new(0.4375, 0.0, 0.4375), DVec3::Z);
    let resist = |t: &Terrain| {
        let onto = ground_ahead(t.world(), ahead, Meters::new(0.1));
        (onto, compaction_ahead(t.world(), &onto, width, |_, _| Meters::new(-0.2)).value())
    };
    close(resist(&terrain).1, work(snow, 0.15) + work(loam, 0.05), 1e-9);
    // Pressed there, the cell remembers it: its datum is the snow's surface still, and pressing it as deep again is no
    // work.
    let edits = remembered_each(terrain.world(), rut_edits(&commit(-0.2, 0.0)), width, Pascals::new(1e9));
    let commits = edits.into_iter().zip(0u32..).map(|(edit, sub)| Commit { body: 1, sub, edit }).collect();
    let _ = terrain.step(commits, &Weather::default(), DT);
    close(pressed_depth(terrain.world(), cell, width).value(), 0.2, 1e-9);
    let (onto, again) = resist(&terrain);
    assert!(onto.iter().all(|a| a.datum.value().abs() < 1e-9), "{onto:?}");
    assert!(again < 1e-3 * work(loam, 0.05), "{again} N");
}

/// Paving pressed by a tyre over its edge remembers the pressure and has not sunk: its datum is its surface.
/// Ground cut down to the lower of two soils and then pressed 3 cm there was pressed 3 cm, and not from where the upper soil's
/// top had been: 0.3 m of loam over clay, cut to 40 µm short of the clay, as a blade's edge leaves one cell in a slope of them.
/// And ground trimmed in one soil keeps of the pressure it carried what reached so deep, `exp(-c / 0.5 m)`; cut down to another
/// soil it keeps none of it.
#[test]
fn ground_a_tool_dug_was_not_pressed_there() {
    let layers = [(SoilKind::Loam, 3 * PER_METER / 10), (SoilKind::Clay, 3 * PER_METER)];
    let mut w = World::new(MacroMap::flat(0, Strata::new(&layers)));
    let (cell, width) = (CellPos::new(4, 4), Meters::new(0.6));
    let top = i32::try_from(3 * PER_METER / 10).unwrap();
    let _ = w.press(cell, 0, (Pascals::new(200e3), width));
    w.set_bank(cell, -top + 1);
    // On clay, 3 cm take the pressure of Bekker's curve for it.
    let floor = i64::from(-top) - 3 * PER_METER / 100;
    let p = virgin_pressure(&w, cell, (-0.3, -0.33), width);
    let _ = w.press(cell, floor, (p, width));
    let z = pressed_depth(&w, cell, width).value();
    assert!((z - 0.03).abs() < 1e-4, "{z} m");
    let _ = w.press(CellPos::new(9, 4), 0, (Pascals::new(200e3), width));
    for cut in 1..=4 {
        w.set_bank(CellPos::new(9, 4), -cut * i32::try_from(PER_METER / 40).unwrap());
    }
    let left = w.preconsolidation(CellPos::new(9, 4)).value();
    let want = 200e3 * libm::exp(-0.1 / 0.5);
    assert!((left - want).abs() < 1e-3 * want, "{left} Pa against {want}");
    w.set_bank(CellPos::new(9, 4), -top - 100);
    assert_eq!(w.preconsolidation(CellPos::new(9, 4)).value(), 0.0);
}

#[test]
fn paving_has_no_depth_whatever_pressed_it() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let commits = rut_edits(&commit(-0.05, 320e3)).into_iter().zip(0u32..);
    let _ = terrain.step(commits.map(|(edit, sub)| Commit { body: 1, sub, edit }).collect(), &Weather::default(), DT);
    let cell = CellPos::new(3, 3);
    assert_eq!(terrain.world().solid_units(cell), 0);
    assert_eq!(pressed_depth(terrain.world(), cell, Meters::new(0.25)).value(), 0.0);
}

/// Loam dug 10 cm deep to the clay under it and laid back tilled, `1 / 0.8` as thick: a contact meets the tilled loam
/// from its own top, a quarter as stiff as its bank (Terzaghi's loose ground), and the clay under it from the cut's floor.
#[test]
fn ploughed_ground_is_met_as_its_fill_and_then_the_bank_under_it() {
    let map = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 2_500), (SoilKind::Clay, 5 * PER_METER)]));
    let cell = CellPos::new(3, 3);
    let edits = [
        Edit::Bank { cell, units: -2_500 },
        Edit::Deposit { cell, kind: SoilKind::Loam, ticks: 3_125 * 1_400 },
        Edit::Till { cell },
    ];
    let mut terrain = Terrain::new(map);
    let commits = edits.into_iter().zip(0u32..).map(|(edit, sub)| Commit { body: 1, sub, edit }).collect();
    let _ = terrain.step(commits, &Weather::default(), DT);
    assert_eq!(terrain.world().solid_units(cell), 625);
    let met: Vec<_> = crossed(terrain.world(), cell, 0.025, -0.15).collect();
    let want = [(SoilKind::Loam, 0.0, 0.125), (SoilKind::Clay, 0.125, 0.175)];
    assert_eq!(met.len(), want.len());
    for (got, (kind, top, bottom)) in met.iter().zip(want) {
        let bank = wetted(kind, 0.0);
        let part = if kind == SoilKind::Loam { 0.25 } else { 1.0 };
        assert_eq!(got.law, Bekker { k_c: bank.k_c * part, k_phi: bank.k_phi * part, ..bank });
        assert!((got.top - top).abs() < 1e-9 && (got.bottom - bottom).abs() < 1e-9, "{met:?}");
    }
}

/// Loam that gives 25 nm/Pa under a 0.5 m track, pressed to a rut and let spring back: the drag is the area inside its
/// loading loop, up its elastic line to Bekker's curve, down that and back up the line, added up by hand here; a rut
/// pressed in two goes costs what it costs in one; a contact in a rut that leaves it no deeper pays nothing; and soil
/// that hardly gives is Bekker's own (issue #134).
#[test]
fn soil_that_springs_back_costs_its_loading_loop() {
    let width = Meters::new(0.5);
    let law = wetted(SoilKind::Loam, 0.0);
    let close = |got: f64, want: f64, within: f64| {
        assert!((got - want).abs() <= within * want.abs(), "{got} for {want}");
    };
    let soil = Springing { give: 25e-9, most: Pascals::new(1e9) };
    let (cell, ahead) = (CellPos::new(3, 3), (DVec3::new(0.4375, 0.0, 0.4375), DVec3::Z));
    let drag = |t: &Terrain, rut: f64, soil: Springing| {
        let onto = ground_ahead(t.world(), ahead, width);
        compaction_springing(t.world(), &onto, (width, |_, _| Meters::new(-rut)), soil).value()
    };
    let mut terrain = Terrain::new(loam());
    // The loop, walked: the soil is pressed a micrometre at a time against the lower of its line and the curve.
    let (mut z, mut work, mut p) = (0.0_f64, 0.0_f64, 0.0_f64);
    while z - soil.give * p < 0.01 {
        let next = law.pressure(width, Meters::new(z + 1e-6)).value().min((z + 1e-6) / soil.give);
        work += 0.5 * (p + next) * 1e-6;
        (z, p) = (z + 1e-6, next);
    }
    let loop_area = 0.5 * (work - 0.5 * soil.give * p * p);
    let whole = drag(&terrain, 0.01, soil);
    close(whole, loop_area, 1e-3);
    // Between the work to the rut and to the depth it was pressed to.
    let bekker = |to: f64| {
        let onto = ground_ahead(terrain.world(), ahead, width);
        compaction_ahead(terrain.world(), &onto, width, |_, _| Meters::new(-to)).value()
    };
    assert!(bekker(0.01) < whole && whole < bekker(z), "{whole} N outside {} to {}", bekker(0.01), bekker(z));
    close(drag(&terrain, 0.01, Springing { give: 1e-14, ..soil }), bekker(0.01), 1e-3);
    // Half of it first: that rut remembered, the rest costs the rest, and no more than it leaves is asked of it.
    let first = drag(&terrain, 0.005, soil);
    let edits = remembered_each(terrain.world(), rut_edits(&commit(-0.005, 0.0)), width, Pascals::new(1e9));
    let commits = edits.into_iter().zip(0u32..).map(|(edit, sub)| Commit { body: 1, sub, edit }).collect();
    let _ = terrain.step(commits, &Weather::default(), DT);
    // To the steps a cell remembers its pressure in, 0.8 % of this depth.
    close(pressed_depth(terrain.world(), cell, width).value(), 0.005, 1e-2);
    close(first + drag(&terrain, 0.01, soil), whole, 1e-2);
    assert!(drag(&terrain, 0.005, soil) < 1e-2 * whole);
}

/// Loam rising `east` along `x` and `south` along `z`, metres a metre, over each 2 m macro cell.
fn hill(east: f64, south: f64) -> MacroMap {
    let mut map = loam();
    let side = MACRO_CELLS_PER_TILE;
    #[expect(clippy::as_conversions, reason = "whole millimetres of a test's hill")]
    let height = |i: i64, j: i64| ((i as f64 * east + j as f64 * south) * 2e3).round() as i32;
    for (tx, tz) in [(-1, -1), (-1, 0), (0, -1), (0, 0)] {
        let mut tile = MacroTile::filled(MacroCell::default());
        for (i, j) in (0..side).flat_map(|i| (0..side).map(move |j| (i, j))) {
            tile.cell_mut(i, j).unwrap().elevation_mm = height(tx * side + i, tz * side + j);
        }
        map.set_tile(tx, tz, tile);
    }
    map
}

/// On a hill of 30°, whichever way it falls, a contact 5 cm deep square to the ground meets the pressure, the
/// compaction resistance and the memory it meets 5 cm deep on the level (Bekker's `z` is the plate's travel square to
/// the ground it bears on: Bekker 1969; Wong 2008, §2.4), where 5 cm straight down is 13 % less of the soil and bears
/// 10 % less (issue #135).
#[test]
fn a_hillside_is_pressed_square_to_its_ground() {
    let (width, sunk) = (Meters::new(0.5), 0.05);
    let law = wetted(SoilKind::Loam, 0.0);
    let close = |got: f64, want: f64, within: f64| {
        assert!((got - want).abs() <= within * want.abs(), "{got} for {want}");
    };
    let slope = libm::tan(core::f64::consts::FRAC_PI_6);
    let soil = Springing { give: 25e-9, most: Pascals::new(1e9) };
    let level = {
        let terrain = Terrain::new(loam());
        let onto = ground_ahead(terrain.world(), (DVec3::new(0.4375, 0.0, 0.4375), DVec3::Z), width);
        let low = |_, _| Meters::new(-sunk);
        [
            compaction_ahead(terrain.world(), &onto, width, low).value(),
            compaction_springing(terrain.world(), &onto, (width, low), soil).value(),
        ]
    };
    for (east, south) in [(slope, 0.0), (0.0, -slope), (0.6 * slope, 0.8 * slope)] {
        let mut terrain = Terrain::new(hill(east, south));
        let cell = CellPos::new(3, 3);
        let cos = lean(terrain.world(), cell);
        close(cos, libm::cos(core::f64::consts::FRAC_PI_6), 1e-3);
        // One point's datum, four times over: the cells beside it stand higher or lower.
        let point = |world: &World| {
            let bank = f64::from(i32::try_from(world.solid_units(cell)).unwrap()) * 40e-6;
            let yielded = pressed_depth(world, cell, width);
            [Ahead { cell, datum: Meters::new(bank + yielded.value()), yielded }; 4]
        };
        let onto = point(terrain.world());
        let datum = onto[0].datum.value();
        let low = datum - sunk / cos;
        let bears = virgin_pressure(terrain.world(), cell, (datum, low), width);
        close(bears.value(), law.pressure(width, Meters::new(sunk)).value(), 1e-9);
        close(datum - yields_to(terrain.world(), cell, datum, width, bears), sunk / cos, 1e-9);
        close(compaction_ahead(terrain.world(), &onto, width, |_, _| Meters::new(low)).value(), level[0], 1e-6);
        close(
            compaction_springing(terrain.world(), &onto, (width, |_, _| Meters::new(low)), soil).value(),
            level[1],
            1e-6,
        );
        // Pressed there, the cell remembers it and its datum stays the hill's.
        let press = Edit::Press {
            cell,
            floor: super::rut::floor_units(low),
            pressure: Pascals::new(0.0),
            berms: [cell; 2],
            right: 0,
        };
        let edits = remembered_each(terrain.world(), vec![press], width, Pascals::new(1e9));
        let commits = edits.into_iter().zip(0u32..).map(|(edit, sub)| Commit { body: 1, sub, edit }).collect();
        let _ = terrain.step(commits, &Weather::default(), DT);
        println!(
            "solid {} pressed {}",
            terrain.world().solid_units(cell),
            pressed_depth(terrain.world(), cell, width).value()
        );
        let again = point(terrain.world())[0].datum.value();
        assert!((again - datum).abs() < 1e-3 * sunk, "the hill at {datum} reads {again}");
    }
}

/// A rut pressed 8 cm into wet loam stays 8 cm deep to whatever reads it as the frost goes 40 cm down, cools and comes out
/// again, and one pressed 1 cm further into the frozen ground is 9 cm deep after the thaw.
#[test]
fn frost_leaves_a_ruts_depth_as_it_was() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * PER_METER)])));
    let (cell, width) = (CellPos::new(3, 3), Meters::new(0.3));
    let press = |terrain: &mut Terrain, floor: i64| {
        let edit = Edit::Press { cell, floor, pressure: Pascals::new(0.0), berms: [CellPos::new(9, 9); 2], right: 0 };
        let edits = remembered_on(
            terrain.world(),
            vec![edit],
            (DVec3::ZERO, [0.0, 1.0, 0.0]),
            width,
            Pascals::new(f64::INFINITY),
        );
        let commits = edits.into_iter().map(|edit| Commit { body: 1, sub: 0, edit }).collect();
        let _ = terrain.step(commits, &Weather::default(), DT);
    };
    let freeze = |terrain: &mut Terrain, cm: u32, skin: u16| {
        terrain.lay_weather(|_, patch| {
            patch.set_ground(cell, 200, Depths { frozen: cm * 10_000_000, ..Depths::default() });
            patch.set_road(RoadFilm { temperature_ck: skin, ..RoadFilm::default() });
        });
    };
    let deep = |terrain: &Terrain, want: f64| {
        let got = pressed_depth(terrain.world(), cell, width).value();
        assert!((got - want).abs() < 1e-4, "{got} m, not {want}");
    };
    press(&mut terrain, 0);
    freeze(&mut terrain, 0, 28_315);
    press(&mut terrain, -2_000);
    deep(&terrain, 0.08);
    for (cm, skin) in [(10, 27_215), (40, 25_315)] {
        freeze(&mut terrain, cm, skin);
        deep(&terrain, 0.08);
    }
    press(&mut terrain, -2_250);
    freeze(&mut terrain, 0, 28_315);
    deep(&terrain, 0.09);
}

/// Soaked clay pressed 40 cm down a 40 µm unit at a time, each press reading its ground back from the last one's memory, was
/// 40 cm deep to start with to the last press as to the first: rounding by rounding it does not creep.
#[test]
fn a_rut_pressed_by_the_hairbreadth_keeps_its_ground() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 5 * PER_METER)])));
    let (cell, width) = (CellPos::new(3, 3), Meters::new(0.5));
    let made = Edit::Bank { cell, units: 0 };
    let _ = terrain.step(vec![Commit { body: 1, sub: 0, edit: made }], &Weather::default(), DT);
    terrain.lay_weather(|_, patch| patch.set_ground(cell, 255, Depths::default()));
    for floor in 1..=10_000 {
        let edit =
            Edit::Press { cell, floor: -floor, pressure: Pascals::new(0.0), berms: [CellPos::new(9, 9); 2], right: 0 };
        let edits = remembered_each(terrain.world(), vec![edit], width, Pascals::new(f64::INFINITY));
        let commits = edits.into_iter().map(|edit| Commit { body: 1, sub: 0, edit }).collect();
        let _ = terrain.step(commits, &Weather { rain: MetersPerSecond::new(1e-6), ..Weather::default() }, DT);
    }
    let deep = pressed_depth(terrain.world(), cell, width).value();
    println!("{deep} m");
    assert!((deep - 0.4).abs() < 0.01, "{deep} m");
}

/// Loam with 6 cm lying loose on it that a shoe comes onto and presses 300 kPa through, 5 cm into the ground: the pressure is the
/// loam's, which Bekker's law has 0.3 m wide steel sink into it by `(p / k)^(1 / n)`, 0.10 m. Made over as if the loose
/// soil had only packed, it stood for 0.6 m, and a dozer's tracks paid for ground that never was.
#[test]
fn a_press_through_a_thin_loose_layer_is_the_grounds_under_it() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * PER_METER)])));
    let (cell, width, pressure) = (CellPos::new(3, 3), Meters::new(0.3), Pascals::new(3e5));
    // 1,500 units of 40 µm, each as many ticks as loose loam's 1,400 kg/m³.
    let ticks = 1_500 * 1_400;
    let berms = [CellPos::new(9, 9); 2];
    let edits = [
        Edit::Deposit { cell, kind: SoilKind::Loam, ticks },
        Edit::Till { cell },
        Edit::Press { cell, floor: -PER_METER / 20, pressure, berms, right: 0 },
    ];
    for edit in edits {
        let _ = terrain.step(vec![Commit { body: 1, sub: 0, edit }], &Weather::default(), DT);
    }
    assert!(terrain.world().fill(cell).is_empty());
    let deep = pressed_depth(terrain.world(), cell, width).value();
    let hand = SoilKind::Loam.params().sinkage.sinkage(width, pressure).value();
    println!("{deep} m, by hand {hand}");
    assert!((deep - hand).abs() < 1e-3 * hand && hand < 0.11, "{deep} m against {hand}");
}
