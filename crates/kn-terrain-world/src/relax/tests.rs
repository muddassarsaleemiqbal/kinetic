use kn_terrain_soil::SoilKind;
use kn_units::Meters;

use crate::coord::{BlockKey, CellPos, DIRS, PatchKey, UNITS_PER_CELL};
use crate::macro_tile::MacroMap;
use crate::patch::Depths;
use crate::relax::gather::{part, within};
use crate::relax::plan::{GENTLEST, plan_block};
use crate::relax::share::{apportion, split, splits, whole};
use crate::relax::window::{Window, loose_units};
use crate::relax::{SETTLE, START_MARGIN, relax_pass};
use crate::strata::Strata;
use crate::world::World;

/// A loose-sand dump of `cubic_meters` spread on the 4 × 4 cells at the origin (a bucket's mouth).
fn dump(kind: SoilKind, cubic_meters: f64) -> World {
    dump_on(MacroMap::flat(100_000, Strata::new(&[])), kind, cubic_meters)
}

/// [`dump`] on `map`.
fn dump_on(map: MacroMap, kind: SoilKind, cubic_meters: f64) -> World {
    let mut w = World::new(map);
    // One cell's 0.015625 m² times 40 µm is 625 mm³; a unit of loose soil weighs its loose density in ticks.
    let rho = kind.params().loose_density.value();
    let units_per_cell = cubic_meters / 16.0 / 0.015625 / 40e-6;
    let ticks = crate::relax::floor_u64(libm::round(units_per_cell * rho)).unwrap().try_into().unwrap();
    for z in 0..4 {
        for x in 0..4 {
            assert!(w.deposit(CellPos::new(x, z), kind, ticks));
        }
    }
    w
}

/// Passes until nothing flows, at most `cap`.
fn settle(w: &mut World, cap: usize) -> usize {
    for pass in 1..=cap {
        if relax_pass(w) == 0 {
            return pass;
        }
    }
    cap
}

/// The surface at `cell` in units.
fn surface(w: &World, cell: CellPos) -> f64 {
    f64::from(i32::try_from(w.solid_units(cell)).unwrap()) + loose_units(w.loose_ticks(cell))
}

#[test]
fn a_dump_settles_with_its_mass_exact_and_no_slope_past_the_starting_angle() {
    let mut w = dump(SoilKind::Sand, 1.2);
    let before = w.total();
    let passes = settle(&mut w, 5000);
    assert!(passes < 5000, "did not settle");
    assert_eq!(w.total(), before, "mass changed");
    assert_eq!(w.active_count(), 0, "a settled heap stays awake");
    let start = libm::tan(SoilKind::Sand.params().repose.value() + START_MARGIN);
    let mut steepest = 0.0f64;
    for z in -40..44 {
        for x in -40..44 {
            let c = CellPos::new(x, z);
            if w.loose_ticks(c).iter().all(|&n| n == 0) {
                continue;
            }
            for d in &DIRS {
                let run =
                    f64::from(i32::try_from(UNITS_PER_CELL).unwrap()) * if d.diagonal { 2f64.sqrt() } else { 1.0 };
                let drop = surface(&w, c) - surface(&w, c.step(*d));
                assert!(drop <= start * run + SETTLE + 1e-6, "slope past start at {c:?} {d:?}: {drop}");
                steepest = steepest.max(drop / run);
            }
        }
    }
    // It stands between its stopping and starting angles: settled, not slumped flat.
    let stop = libm::tan(SoilKind::Sand.params().repose.value());
    assert!(steepest >= stop, "heap slumped below its angle of repose: {steepest}");
    eprintln!("sand dump: {passes} passes, steepest link {:.2}°", libm::atan(steepest).to_degrees());
}

#[test]
fn the_same_result_on_one_thread_and_on_ten() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut w = dump(SoilKind::Clay, 0.8);
            assert!(w.deposit(CellPos::new(20, 3), SoilKind::Gravel, 900_000_000));
            for _ in 0..60 {
                relax_pass(&mut w);
            }
            w
        })
    };
    assert_eq!(run(1), run(10));
}

#[test]
fn five_kinds_in_one_block_widen_it_and_keep_every_tick() {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[])));
    let kinds = [SoilKind::Sand, SoilKind::Loam, SoilKind::Clay, SoilKind::Gravel, SoilKind::Snow];
    for (i, k) in (0i64..).zip(kinds.iter()) {
        assert!(w.deposit(CellPos::new(i, 0), *k, 400_000_000));
    }
    let before = w.total();
    settle(&mut w, 5000);
    assert_eq!(w.total(), before);
    for k in kinds {
        assert_eq!(w.total().ticks(k), 400_000_000);
    }
}

/// 0.8 m³ of silt lies at 30° dry and at 10° saturated (`terrain.md` §3.6: 8° to 12°). A cone's radius is `(3 V / (π tan θ))^⅓`: 1.10 m and
/// 0.63 m high dry, 1.63 m and 0.29 m high wet, all of it topsoil. A heap over 0.3 m deep keeps a dry core under its wet skin: half and half
/// at 0.6 m, `atan((tan 30° + tan 10°) / 2)` = 20.65°.
#[test]
fn a_dry_heap_slumps_to_a_slurrys_angle_once_it_is_soaked() {
    let mut w = dump(SoilKind::Silt, 0.8);
    let _ = settle(&mut w, 5000);
    let (total, dry) = (w.total(), steepest(&w));
    assert!(dry >= libm::tan(SoilKind::Silt.params().repose.value()), "{dry}");
    assert_eq!(w.active_count(), 0);
    for z in -40..44 {
        for x in -40..44 {
            w.set_ground(CellPos::new(x, z), 255, crate::patch::Depths::default());
        }
    }
    let core = w.lies(CellPos::new(0, 0), SoilKind::Silt, kn_units::Meters::new(0.6)).value().to_degrees();
    assert!((core - 20.65).abs() < 0.01, "{core}");
    assert!(w.active_count() > 0, "the wet wakes it");
    let _ = settle(&mut w, 20_000);
    let wet = libm::atan(steepest(&w)).to_degrees();
    assert!((9.0..=12.5).contains(&wet), "{wet}");
    assert_eq!(w.total(), total);
}

/// A heap of sand damped a tenth full lies at 45° and slumps when it dries out; frozen while it was damp it stands, as wet as may be,
/// until its top thaws, and then slumps to what the water in it has it lie at, 22° when that fills it, and
/// 28° at the middle, where the topsoil's 0.3 m of water lies over 0.08 m of damp core.
#[test]
fn damp_and_frost_hold_a_heap_up() {
    let mut w = dump_on(MacroMap::flat(100_000, Strata::new(&[])).with_moisture(26), SoilKind::Sand, 0.3);
    let lay = |w: &mut World, byte: u8, frozen: u32| {
        let depths = crate::patch::Depths { frozen, ..crate::patch::Depths::default() };
        for c in (-40..44).flat_map(|z| (-40..44).map(move |x| CellPos::new(x, z))) {
            w.set_ground(c, byte, depths);
        }
    };
    let at = |w: &World| libm::atan(steepest(w)).to_degrees();
    let _ = settle(&mut w, 5000);
    let damp = at(&w);
    assert!((45.0..=48.0).contains(&damp), "{damp}");
    lay(&mut w, 255, 100_000_000);
    let _ = settle(&mut w, 5000);
    assert_eq!(at(&w), damp, "frozen it stands");
    lay(&mut w, 255, 0);
    let _ = settle(&mut w, 20_000);
    let soaked = at(&w);
    assert!((22.0..=28.0).contains(&soaked), "{soaked}");
}

/// The steepest link from any cell with loose soil, as a tangent.
fn steepest(w: &World) -> f64 {
    let mut most = 0.0f64;
    for c in (-40..44).flat_map(|z| (-40..44).map(move |x| CellPos::new(x, z))) {
        if w.loose_ticks(c).iter().any(|&n| n > 0) {
            for d in &DIRS {
                let run =
                    f64::from(i32::try_from(UNITS_PER_CELL).unwrap()) * if d.diagonal { 2f64.sqrt() } else { 1.0 };
                most = most.max((surface(w, c) - surface(w, c.step(*d))) / run);
            }
        }
    }
    most
}

/// The whole part read from a float's bits is the same number the old bit-by-bit search gave, over the whole
/// range the terrain uses: ticks, cell counts, heights in 40 µm units and the far ends of the range.
#[test]
fn the_whole_part_of_a_float_is_read_exactly() {
    use crate::relax::floor_u64;
    /// The old way: the whole part found by halving, kept here as the answer to check against.
    fn by_search(x: f64) -> Option<u64> {
        fn whole_u32(x: f64) -> Option<u32> {
            if !(0.0..4_294_967_296.0).contains(&x) {
                return None;
            }
            let mut out = 0u32;
            let mut left = libm::floor(x);
            for bit in (0..32).rev() {
                let w = f64::from(1u32 << bit);
                if left >= w {
                    left -= w;
                    out |= 1 << bit;
                }
            }
            Some(out)
        }
        if !x.is_finite() || x < 0.0 || x >= 18_446_744_073_709_551_616.0 {
            return None;
        }
        let w = libm::floor(x);
        let hi = libm::floor(w / 4_294_967_296.0);
        let lo = w - hi * 4_294_967_296.0;
        Some((u64::from(whole_u32(hi)?) << 32) | u64::from(whole_u32(lo)?))
    }
    let mut seen = 0u32;
    let mut check = |x: f64| {
        assert_eq!(floor_u64(x), by_search(x), "{x}");
        seen += 1;
    };
    for n in 0..4096u32 {
        let x = f64::from(n);
        check(x);
        check(x + 0.5);
        check(x + 0.999_999);
        check(x * 1_000_003.0);
        check(x * 4_294_967_296.0);
        check(libm::sqrt(x) * 1e12);
    }
    for p in 0..64u32 {
        let two = libm::pow(2.0, f64::from(p));
        check(two);
        check(two - 1.0);
        check(two + 1.0);
        check(two * 1.5);
    }
    for x in [
        0.0,
        -0.0,
        0.25,
        -1.0,
        -1e9,
        f64::MIN_POSITIVE,
        18_446_744_073_709_549_568.0,
        18_446_744_073_709_551_616.0,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NAN,
        f64::MAX,
    ] {
        check(x);
    }
    assert_eq!(floor_u64(0.0), Some(0));
    assert_eq!(floor_u64(0.9), Some(0));
    assert_eq!(floor_u64(1.0), Some(1));
    assert_eq!(floor_u64(18_446_744_073_709_549_568.0), Some(18_446_744_073_709_549_568));
    assert_eq!(floor_u64(18_446_744_073_709_551_616.0), None);
    assert_eq!(floor_u64(-0.5), None);
    assert!(seen > 24_000, "{seen}");
}

/// Soil that sleeps would not move if it were looked at, and is down as resting: a heap over a corner where four blocks meet, dropped on and dug at as it runs out, is
/// looked at whole after every pass.
#[test]
fn soil_that_sleeps_has_nowhere_to_go() {
    let mut w = dump(SoilKind::Sand, 0.8);
    let mut slept = 0;
    for pass in 0..400u32 {
        if pass.is_multiple_of(40) {
            let near = i64::from(pass / 40) - 5;
            assert!(w.deposit(CellPos::new(near, 14 - near), SoilKind::Loam, 60_000));
            let _ = w.take_loose(CellPos::new(-near, 15), SoilKind::Sand, 40_000);
        }
        let _ = relax_pass(&mut w);
        for (key, block) in w.loose.iter().filter(|(key, _)| w.active.binary_search(key).is_err()) {
            assert!(plan_block(&w, key).flows.is_empty() && block.flowing() == [0; 4], "{key:?} in pass {pass}");
            slept += 1;
        }
    }
    assert!(slept > 400, "{slept}");
}

/// On rough ground whose steps sit about the slopes asked for, the cells told as worth a look a row at a time are those that asking each cell for its
/// eight neighbours finds, by the one slope where it moves and by the other where it rests.
#[test]
fn a_blocks_steep_cells_are_those_found_one_by_one() {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Sand, 125_000)])));
    let mut seed = 5u32;
    for (x, z) in (-1..17).flat_map(|z| (-1..17).map(move |x| (x, z))) {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        w.set_bank(CellPos::new(x, z), i32::try_from(seed >> 20).unwrap());
    }
    let window = Window::around(&w, BlockKey::of(CellPos::new(0, 0)));
    for scale in [300.0, 1_000.0, 2_500.0] {
        let [flows, starts] = [[1.0, 1.4], [1.2, 1.5]].map(|both| both.map(|n| n * scale));
        let moving = [0x0123_4567_89AB_CDEF, u64::MAX, 0, 0xF0F0_F0F0_0F0F_0F0F];
        let steep = window.steep(moving, [flows, starts]);
        let mut told = 0;
        for (z, row) in steep.iter().enumerate() {
            for x in 0..16 {
                let (h, round) = window.round(x, z).unwrap();
                let i = 16 * z + x;
                let [axial, diagonal] = if moving[i / 64] >> (i % 64) & 1 == 1 { flows } else { starts };
                let is = round.iter().zip(&DIRS).any(|(toe, d)| h - toe > if d.diagonal { diagonal } else { axial });
                assert_eq!(row >> x & 1 == 1, is, "{x} {z}");
                told += u32::from(is);
            }
        }
        assert!(told > 0 && (told < 256 || scale < 1_000.0), "{told}");
    }
}

/// The one cell that is looked up for all the flows that land in a part of a block lies in that part, of that block.
#[test]
fn a_parts_one_cell_lies_in_it() {
    let key = BlockKey::of(CellPos::new(-20, 40));
    for (place, cell) in (0..9u8).flat_map(|place| (0..=u8::MAX).map(move |cell| (place, cell))) {
        let part_of = part(place, cell);
        let to = within(key, u32::from(part_of));
        assert_eq!(BlockKey::of(to), key.offset(i64::from(place % 3) - 1, i64::from(place / 3) - 1), "{place} {cell}");
        assert_eq!(part(place, u8::try_from(to.in_block()).unwrap()), part_of, "{place} {cell}");
    }
}

/// In floats a total splits just as in integers, up to where the products stop being exact, with ties, parts of nothing and totals over the parts' sum.
#[test]
fn a_total_splits_in_floats_as_in_integers() {
    let mut seed = 7u64;
    let mut next = |bits: u64| {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (seed >> 20) & ((1 << bits) - 1)
    };
    let real = |n: u64| f64::from(u32::try_from(n).unwrap());
    let mut split_exactly = 0;
    for n in 0..60_000 {
        let bits = 1 + next(5) % 27;
        let mut parts = [0; 8].map(|_| if next(2) == 0 { 0 } else { next(bits) });
        if n % 5 == 0 {
            parts = parts.map(|p| if p > 0 { parts[0] } else { 0 });
        }
        let size = 1 + next(5) % 31;
        let (sum, total) = (parts.iter().sum::<u64>(), next(size));
        if splits(real(total), real(sum)) {
            split_exactly += 1;
            let out = split(real(total), &parts.map(real), real(sum));
            assert_eq!(out.map(|x| u64::from(whole(x))), apportion(total, parts), "{total} among {parts:?}");
        }
    }
    assert!(split_exactly > 50_000, "{split_exactly}");
}

/// No soil of any kind lies flatter than the slope its cells are passed over by, or starts to slide at a flatter one than that, by any water in its
/// skin and in its core, however deep it lies, frozen or not.
#[test]
fn no_soil_lies_flatter_than_its_kinds_gentlest() {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let cell = CellPos::new(3, 3);
    w.make(PatchKey::of(cell));
    for (kind, [stops, starts]) in SoilKind::ALL.into_iter().zip(*GENTLEST) {
        let mut flattest = f64::INFINITY;
        for (moisture, frozen) in (0..=u8::MAX).flat_map(|byte| [(byte, 0), (byte, 400_000_000)]) {
            w.set_ground(cell, moisture, Depths { frozen, ..Depths::default() });
            for deep in [0.01, 0.3, 2.0] {
                let angle = w.lies(cell, kind, Meters::new(deep)).value();
                assert!(libm::tan(angle) > stops && libm::tan(angle + START_MARGIN) > starts, "{kind:?} {moisture}");
                flattest = flattest.min(libm::tan(angle));
            }
        }
        assert!(stops > 0.99 * flattest, "{kind:?}: {stops} {flattest}");
    }
}

/// A heap of three kinds slides the same whether or not its blocks keep all eight, for two more that lie in the next block and in a corner of its own.
#[test]
fn a_heap_slides_the_same_in_a_block_of_all_kinds() {
    let heap = |wide: bool| {
        let mut w = World::new(MacroMap::flat(100_000, Strata::new(&[])));
        for (n, kind) in (0..).zip([SoilKind::Silt, SoilKind::Clay, SoilKind::Sand, SoilKind::Clay, SoilKind::Silt]) {
            assert!(w.deposit(CellPos::new(5 + n % 2, 5), kind, 20_000_000 + 5_000_000 * u32::try_from(n).unwrap()));
        }
        for kind in [SoilKind::Gravel, SoilKind::Peat].into_iter().filter(|_| wide) {
            assert!(w.deposit(CellPos::new(15, 15), kind, 50));
        }
        for _ in 0..12 {
            let _ = relax_pass(&mut w);
        }
        (w.loose.get(BlockKey::of(CellPos::new(5, 5))).unwrap().few().is_some(), w)
    };
    let ((few, narrow), (still_few, wide)) = (heap(false), heap(true));
    assert!(few && !still_few);
    for (x, z) in (-4..14).flat_map(|z| (-4..14).map(move |x| (x, z))) {
        let cell = CellPos::new(x, z);
        assert_eq!(narrow.loose_ticks(cell), wide.loose_ticks(cell), "{cell:?}");
    }
    assert!(narrow.loose_ticks(CellPos::new(4, 4)) != [0; 8]);
}
