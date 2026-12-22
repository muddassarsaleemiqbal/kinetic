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
use kn_terrain_soil::SoilKind;
use kn_terrain_tool::{PloughBody, Tool, plough, rip};
use kn_terrain_world::{CELL, CellPos, MacroMap, Strata};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians, Seconds};

use super::{Throw, Tine};

const DT: Seconds = Seconds::new(1.0 / 240.0);
/// The lip's line: the middle of the cells of row 8.
const LINE: f64 = 8.5 * 0.125;
/// The pressure that pressed the strip.
const PRESSED: f64 = 200e3;

/// Loam `depth` deep at 1 m/s under a lip `width` wide at `rake`.
fn loam(depth: f64, width: f64, rake: f64) -> Tool {
    let soil = SoilKind::Loam.params();
    let density = soil.bank_density.value();
    Tool {
        rake: Radians::new(rake.to_radians()),
        depth: Meters::new(depth),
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
}

/// Drives a tine `depth` deep, `width` wide at `rake`, laying its soil by `throw`, 1 m through pressed loam.
fn run(depth: f64, width: f64, rake: f64, throw: Throw) -> Run {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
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
    Run { draft: tine.draft(&w).value(), held: tine.held().total(), terrain }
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
    let throw = Throw::Turned { turn: Radians::new(40f64.to_radians()), side: Meters::new(0.35) };
    let r = run(0.2, 0.35, 25.0, throw);
    let body = PloughBody { share: loam(0.2, 0.35, 25.0), turn: Radians::new(40f64.to_radians()) };
    let want = plough(&body).unwrap().draft.value();
    assert!((r.draft - want).abs() < 1e-6 * want, "carried {} against {want}", r.draft);
    check_ground(&r, 0.35);
}
