//! A tine resists at its failure load and lays back every tick it broke, where it was or a furrow aside, the ground
//! under it no longer remembering the wheels that pressed it.
//!
//! A 1 m steel block is driven along +x at 1 m/s by an ideal drive (a row that holds the speed, as the plan's rigs
//! before the machines of 1e have), with its tine's lip at its front face, through 2 m of loam whose surface three
//! wheels' worth of pressure, 200 kPa, has pressed along a strip. By hand, the row carries the soil's failure load on
//! the lip at the bank's depth before the stroke: Godwin and Spoor's for a shank (`kn_terrain_tool::rip`), the share,
//! mouldboard and landside's for a plough's body (`kn_terrain_tool::plough`), each checked by hand in its own crate.
//! After a metre, the soil laid down is the soil the bank lost, to the tick; its middle lies on the lip's line for a
//! shank and one furrow's width over for a plough, to within half a cell (the ground's relaxation slumps the swelled
//! strip both ways); and the broken cells remember no pressure, where the pressed ground beside them still does.

use kn_math::DVec3;
use kn_physics::{BodyDesc, ExternalKind, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{SoilKind, scours};
use kn_terrain_tool::{PloughBody, Tool, plough, rip};
use kn_terrain_world::{CELL, CellPos, MacroMap, Strata};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians, Seconds};

use super::board::Board;
use super::{Throw, Tine};

const DT: Seconds = Seconds::new(1.0 / 240.0);
/// The lip's line: the middle of the cells of row 8.
const LINE: f64 = 8.5 * 0.125;
/// The pressure that pressed the strip.
const PRESSED: f64 = 200e3;
/// The length of a mouldboard.
const BOARD: Meters = Meters::new(0.7);

/// Loam `depth` deep at 1 m/s under a lip `width` wide at `rake`.
fn loam(depth: f64, width: f64, rake: f64) -> Tool {
    let soil = SoilKind::Loam.params();
    let density = soil.bank_density.value();
    Tool {
        rake: Radians::new(rake.to_radians()),
        depth: Meters::new(depth),
        slope: Radians::new(0.0),
        width: Meters::new(width),
        crescents: true,
        unit_weight: PascalsPerMeter::new(density * Settings::default().gravity.length()),
        cohesion: soil.cohesion,
        friction: soil.friction,
        tool_friction: soil.steel_friction,
        adhesion: soil.adhesion,
        surcharge: Pascals::new(0.0),
        heaped: Newtons::new(0.0),
        density: KilogramsPerCubicMeter::new(density),
        speed: MetersPerSecond::new(1.0),
    }
}

/// What a run left: the draft the row carried at its end, and the terrain.
struct Run {
    draft: f64,
    terrain: Terrain,
    held: u64,
    clogged: f64,
}

/// Drives a tine `depth` deep, `width` wide at `rake`, laying its soil by `throw`, 1 m through pressed loam.
fn run(depth: f64, width: f64, rake: f64, throw: Throw) -> Run {
    run_in(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])), (depth, width, rake), throw)
}

/// [`run`] in the ground of `map`.
fn run_in(map: MacroMap, (depth, width, rake): (f64, f64, f64), throw: Throw) -> Run {
    let mut terrain = Terrain::new(map);
    let mut pressed = Vec::new();
    for z in 2..16 {
        for x in 0..24 {
            let cell = CellPos::new(x, z);
            let sub = u32::try_from(pressed.len()).unwrap();
            let edit = Edit::Press { cell, floor: 0, pressure: Pascals::new(PRESSED), berms: [cell, cell], right: 0 };
            pressed.push(Commit { body: 0, sub, edit });
        }
    }
    let _ = terrain.step(pressed, &Weather::default(), DT);
    let mut w = World::new(Settings::default());
    // The block's front face at x = 0.75 and its lip `depth` down, across row 8's middle.
    let start = DVec3::new(0.25, 0.5 - depth, LINE);
    let body =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::STEEL, Pose::at(start))).unwrap();
    let half = 0.5 * width;
    let ends = [DVec3::new(0.5, -0.5, -half), DVec3::new(0.5, -0.5, half)];
    let mut tine = Tine::new(&mut w, (body, 5), ends, Radians::new(rake.to_radians()), throw).unwrap();
    let row = |w: &mut World, force: DVec3, moment: DVec3, rate: f64| {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap()
    };
    let _ = row(&mut w, DVec3::X, DVec3::ZERO, 1.0);
    for (force, moment) in [
        (DVec3::Y, DVec3::ZERO),
        (DVec3::Z, DVec3::ZERO),
        (DVec3::ZERO, DVec3::X),
        (DVec3::ZERO, DVec3::Y),
        (DVec3::ZERO, DVec3::Z),
    ] {
        let _ = row(&mut w, force, moment, 0.0);
    }
    for _ in 0..240 {
        assert!(tine.prepare(&mut w, terrain.world()));
        w.step();
        let commits = tine.commits(&w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), DT);
        for (id, mut soil) in terrain.take_cut() {
            assert_eq!(id, 5);
            assert!(tine.fill(&mut soil));
        }
    }
    Run { draft: tine.draft(&w).value(), held: tine.held().total(), terrain, clogged: tine.board()[1] }
}

/// The run's checks but the draft: laid soil equals the bank's loss; its middle is `side` over from the lip's line;
/// the broken cells forgot their load and the strip beside them did not.
fn check_ground(r: &Run, side: f64) {
    let ground = r.terrain.world();
    let dug = ground.dug().unwrap().total();
    assert!(dug > 0, "nothing was cut");
    assert_eq!(ground.total().total() + r.held, dug, "soil lost or made");
    let (mut mass, mut moment) = (0.0, 0.0);
    for z in 0..20 {
        for x in -2..30 {
            let n: u32 = ground.loose_ticks(CellPos::new(x, z)).iter().sum();
            mass += f64::from(n);
            moment += f64::from(n) * (f64::from(i32::try_from(z).unwrap()) + 0.5) * CELL.value();
        }
    }
    let middle = moment / mass;
    println!("laid {:.3} m over", middle - LINE);
    assert!((middle - (LINE + side)).abs() < 0.5 * CELL.value(), "laid about z = {middle}");
    for x in 7..13 {
        assert_eq!(ground.preconsolidation(CellPos::new(x, 8)).value(), 0.0, "cell {x} remembers");
        assert!(ground.preconsolidation(CellPos::new(x, 3)).value() > PRESSED * (1.0 - 1e-6), "the strip forgot");
    }
}

#[test]
fn a_shank_resists_at_godwin_and_spoors_draft_and_heaves_its_slot_in_place() {
    let r = run(0.3, 0.1, 60.0, Throw::InPlace);
    let want = rip(&loam(0.3, 0.1, 60.0)).unwrap().draft.value();
    assert!((r.draft - want).abs() < 1e-6 * want, "carried {} against {want}", r.draft);
    check_ground(&r, 0.0);
}

#[test]
fn a_plough_body_resists_at_its_share_mouldboard_and_landside_and_turns_its_slice_a_furrow_over() {
    let throw = Throw::Turned { turn: Radians::new(40f64.to_radians()), side: Meters::new(0.35), board: BOARD };
    let r = run(0.2, 0.35, 25.0, throw);
    let body = PloughBody {
        share: loam(0.2, 0.35, 25.0),
        turn: Radians::new(40f64.to_radians()),
        board: BOARD,
        rust: 0.0,
        clogged: 0.0,
    };
    let want = plough(&body).unwrap().draft.value();
    assert!((r.draft - want).abs() < 1e-6 * want, "carried {} against {want}", r.draft);
    check_ground(&r, 0.35);
}

/// In clay wet enough to stick, 0.75 of its pores full, the slice stays on the board: after a metre, `1 − 1/e` of the board is
/// clogged, and the soil lies as much less far over, the mean of `1 / e^x` over that metre of the furrow's width (`docs/catalogue/farm.md`).
#[test]
fn a_plough_that_does_not_scour_pushes_its_slice_along() {
    let throw = Throw::Turned { turn: Radians::new(40f64.to_radians()), side: Meters::new(0.35), board: BOARD };
    let map = |wet: u8| MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])).with_moisture(wet);
    let (sticky, crumbly) = (run_in(map(191), (0.2, 0.35, 25.0), throw), run_in(map(102), (0.2, 0.35, 25.0), throw));
    let left = libm::exp(-1.0);
    assert!((sticky.clogged - (1.0 - left)).abs() < 0.01 && crumbly.clogged == 0.0, "clogged {}", sticky.clogged);
    check_ground(&sticky, 0.35 * (1.0 - left));
    check_ground(&crumbly, 0.35);
}

/// What sticks and what slides, and a rusty board: sand rubs it bright, `1 / e` of the rust left for every 0.2 MJ/m² its quartz has
/// rubbed it with; loam that holds together stays on it until half of it is bright.
#[test]
fn a_rusty_board_scours_when_the_slice_has_rubbed_it_bright() {
    let clear = |kind: SoilKind, wet: f64| {
        let s = kn_terrain_soil::Condition::wet(wet).soil(kind, Meters::new(0.1));
        scours((kind, wet), (s.cohesion, s.friction), (s.adhesion, s.steel_friction), Pascals::new(2_000.0))
    };
    let kinds = [(SoilKind::Clay, 0.4, true), (SoilKind::Clay, 0.75, false), (SoilKind::Loam, 0.35, true)];
    for (kind, wet, want) in [&kinds[..], &[(SoilKind::Loam, 0.7, false), (SoilKind::Sand, 0.5, true)]].concat() {
        assert_eq!(clear(kind, wet), want, "{kind:?} at {wet}");
    }
    let sand = SoilKind::Sand.params();
    let share = |kind| Tool {
        cohesion: SoilKind::params(kind).cohesion,
        friction: SoilKind::params(kind).friction,
        tool_friction: SoilKind::params(kind).steel_friction,
        adhesion: SoilKind::params(kind).adhesion,
        density: SoilKind::params(kind).bank_density,
        speed: MetersPerSecond::new(2.0),
        ..loam(0.2, 0.35, 25.0)
    };
    let turn = Radians::new(40f64.to_radians());
    let mut board = Board { rust: 1.0, clogged: 0.0 };
    let presses = sand.bank_density.value() * 4.0 * 0.2 * turn.value() / 0.7;
    let way = 2.0e5 / (0.7 * presses * libm::tan(sand.steel_friction.value()));
    for _ in 0..1000 {
        let _ = board
            .turns(share(SoilKind::Sand), (turn, BOARD), (SoilKind::Sand, 0.0), Meters::new(way / 1000.0))
            .unwrap();
    }
    println!("bright after {way:.0} m of sand");
    assert!((board.rust - libm::exp(-1.0)).abs() < 1e-9 && board.clogged == 0.0, "{board:?}");
    let mut half = |rust| {
        board = Board { rust, clogged: 0.0 };
        let _ = board.turns(share(SoilKind::Loam), (turn, BOARD), (SoilKind::Loam, 0.0), Meters::new(5.0)).unwrap();
        board.clogged
    };
    assert!(half(0.6) > 0.99 && half(0.4) == 0.0);
}

/// Under 0.25 m of loose sand a shank is held by the same bank with the sand's weight on it; a shank whose lip runs in the sand, 0.1 m
/// over the bank, by the sand alone (Godwin and Spoor by hand, `kn_terrain_tool::rip`).
#[test]
fn a_shank_goes_through_loose_soil_and_under_it() {
    let sand = SoilKind::Sand.params();
    let g = Settings::default().gravity.length();
    let height = 0.25;
    let ticks = height * CELL.value() * CELL.value() * sand.loose_density.value() / kn_terrain_soil::TICK.value();
    let held = |lip: f64| {
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
        let laid = (0u32..).zip((0..24).flat_map(|x| (0..16).map(move |z| CellPos::new(x, z))));
        let laid = laid.map(|(sub, cell)| {
            let ticks = u32::try_from(crate::cutter::whole(ticks)).unwrap();
            Commit { body: 0, sub, edit: Edit::Deposit { cell, kind: SoilKind::Sand, ticks } }
        });
        let _ = terrain.step(laid.collect(), &Weather::default(), DT);
        let mut w = World::new(Settings::default());
        let at = Pose::at(DVec3::new(1.0, lip + 0.5, LINE));
        let shape = Shape::cuboid(DVec3::splat(1.0));
        let desc = BodyDesc { velocity: DVec3::X, ..BodyDesc::dynamic(shape, Material::STEEL, at) };
        let body = w.add_body(&desc).unwrap();
        let ends = [DVec3::new(0.5, -0.5, -0.05), DVec3::new(0.5, -0.5, 0.05)];
        let mut tine = Tine::new(&mut w, (body, 5), ends, Radians::new(60f64.to_radians()), Throw::InPlace).unwrap();
        tine.force(&w, terrain.world()).unwrap().draft.value()
    };
    let weight = Pascals::new(height * sand.loose_density.value() * g);
    let under = rip(&Tool { surcharge: weight, ..loam(0.3, 0.1, 60.0) }).unwrap().draft.value();
    let through = Tool {
        cohesion: Pascals::new(0.0),
        adhesion: Pascals::new(0.0),
        friction: sand.repose,
        tool_friction: sand.steel_friction,
        density: sand.loose_density,
        unit_weight: PascalsPerMeter::new(sand.loose_density.value() * g),
        ..loam(0.15, 0.1, 60.0)
    };
    let through = rip(&through).unwrap().draft.value();
    let (got_under, got_through) = (held(-0.3), held(0.1));
    println!("under {got_under:.0} N against {under:.0}, through {got_through:.1} against {through:.1}");
    assert!((got_under - under).abs() < 2e-3 * under && (got_through - through).abs() < 1e-2 * through);
}

/// Half a metre of loam spread as fill, and rolled at 650 kPa: a shank 0.2 m deep in it is held by Godwin and Spoor's draft for loam that holds together with `5 + 60 t` kPa at `28 + 4 t`°,
/// `t` how far it stands from its bank's density to Proctor's greatest (`docs/decisions.md` §644). In the same fill as it fell it is held by the bank's strength.
#[test]
fn a_shank_feels_how_hard_its_fill_is_rolled() {
    let g = Settings::default().gravity.length();
    let ticks = 0.5 * CELL.value() * CELL.value() * SoilKind::Loam.params().loose_density.value();
    let ticks = u32::try_from(crate::cutter::whole(ticks / kn_terrain_soil::TICK.value())).unwrap();
    let held = |passes: u32| {
        let map = MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])).with_moisture(89);
        let mut ground = kn_terrain_world::World::new(map);
        for cell in (0..24).flat_map(|x| (0..16).map(move |z| CellPos::new(x, z))) {
            ground.deposit_wide(cell, SoilKind::Loam, u64::from(ticks));
            ground.till(cell);
            for _ in 0..passes {
                ground.knead(cell, (Pascals::new(650e3), [Meters::new(1.0); 2]), Seconds::new(0.4));
            }
        }
        let (cell, mut w) = (CellPos::under(Meters::new(1.5), Meters::new(LINE)), World::new(Settings::default()));
        let top = crate::cutter::f64_of(ground.solid_units(cell)) * kn_terrain_world::UNIT.value();
        let at = Pose::at(DVec3::new(1.0, top - 0.2 + 0.5, LINE));
        let shape = Shape::cuboid(DVec3::splat(1.0));
        let desc = BodyDesc { velocity: DVec3::X, ..BodyDesc::dynamic(shape, Material::STEEL, at) };
        let body = w.add_body(&desc).unwrap();
        let ends = [DVec3::new(0.5, -0.5, -0.05), DVec3::new(0.5, -0.5, 0.05)];
        let mut tine = Tine::new(&mut w, (body, 5), ends, Radians::new(60f64.to_radians()), Throw::InPlace).unwrap();
        let density = ground.fill(cell)[0].density().value();
        (tine.force(&w, &ground).unwrap().draft.value(), density)
    };
    for passes in [0, 12] {
        let (draft, density) = held(passes);
        let t = ((density - 1_750.0) / 309.2).max(0.0);
        let own = loam(0.2, 0.1, 60.0);
        let damp = kn_terrain_soil::Condition::wet(89.0 / 255.0).soil(SoilKind::Loam, own.depth);
        let tool = Tool {
            cohesion: Pascals::new(5_000.0 + 60_000.0 * t),
            friction: Radians::new((28.0 + 4.0 * t).to_radians()),
            unit_weight: PascalsPerMeter::new(density * g),
            density: KilogramsPerCubicMeter::new(density),
            adhesion: damp.adhesion,
            ..own
        };
        let want = rip(&tool).unwrap().draft.value();
        println!("{passes} passes, {density:.0} kg/m³: {draft:.0} N against {want:.0}");
        assert!((draft / want - 1.0).abs() < 1e-3, "{draft} N against {want}");
        assert!(passes == 0 || t > 0.5, "{density} kg/m³");
    }
}
