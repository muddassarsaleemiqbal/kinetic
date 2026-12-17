//! A bucket driven through a bank cuts the volume its lip sweeps, carries all of it to the tick, and pours it back.
//!
//! A 1 m lip, its face at 60°, is driven at 0.5 m/s along +x for 2 m at 0.4 m under flat clay, held level and
//! square by rows (an ideal drive, as the plan's rigs before the machines of 1e have). By hand: it sweeps 16 × 8 cells
//! of 0.125 m, each 0.4 m (10,000 units of 40 µm) deep, and a unit of bank of whole density `ρ` weighs `ρ` ticks
//! (`terrain.md` §2.4), so it cuts `128 × 10,000 × ρ` ticks, less at most a unit a cell for the floating sum of a
//! cell's swept area.

use kn_math::DVec3;
use kn_physics::{BodyDesc, ExternalKind, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata};
use kn_units::{Meters, Radians, Seconds};

use super::Bucket;

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// Steps `terrain` with `commits` and gives `bucket` what it cut.
fn commit(terrain: &mut Terrain, w: &mut World, bucket: &mut Bucket, commits: Vec<kn_terrain::Commit>) {
    let _ = terrain.step(commits, &Weather::default(), DT);
    for (id, mut soil) in terrain.take_cut() {
        assert_eq!(id, bucket.id());
        assert!(bucket.fill(w, &mut soil));
        assert_eq!(soil.total(), 0);
    }
}

#[test]
fn a_bucket_cuts_what_its_lip_sweeps_carries_it_to_the_tick_and_pours_it_back() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])));
    let mut w = World::new(Settings::default());
    // The lip at the front face's middle height, 0.4 m less half a unit under the surface, from z = 0 to z = 1.
    let start = DVec3::new(-0.25, -0.4 + 20e-6, 0.5);
    let shape = Shape::cuboid(DVec3::new(0.5, 0.5, 1.0));
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let ends = [DVec3::new(0.25, 0.0, -0.5), DVec3::new(0.25, 0.0, 0.5)];
    let floor = (DVec3::new(0.0, -0.25, 0.0), Meters::new(0.5), Meters::new(1.0));
    let mut bucket = Bucket::new(&mut w, (body, 9), ends, Radians::new(60f64.to_radians()), floor).unwrap();
    let row = |w: &mut World, force: DVec3, moment: DVec3, rate: f64| {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap()
    };
    let drive = row(&mut w, DVec3::X, DVec3::ZERO, 0.5);
    for (force, moment) in [(DVec3::Y, DVec3::ZERO), (DVec3::Z, DVec3::ZERO)] {
        let _ = row(&mut w, force, moment, 0.0);
    }
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        let _ = row(&mut w, DVec3::ZERO, axis, 0.0);
    }
    let mut most = 0.0_f64;
    for _ in 0..960 {
        assert!(bucket.prepare(&mut w, terrain.world()));
        w.step();
        most = most.max(bucket.cutter().draft(&w).value());
        let commits = bucket.commits(&w, terrain.world());
        commit(&mut terrain, &mut w, &mut bucket, commits);
    }
    assert!(w.set_external_row(drive, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }));
    let lip = w.pose(body).unwrap().position.x + 0.25;
    assert!((lip - 2.0).abs() < 1e-9, "the lip stopped at {lip} m");
    assert!(most > 0.0, "the bank never resisted the lip");
    let carried = *bucket.load().soil();
    assert_eq!(Some(carried), terrain.world().dug(), "the load is not what the bank lost");
    // A unit of clay's bank, in ticks: its whole density.
    let rho = Strata::new(&[(SoilKind::Clay, 1)]).ticks(0, 1).unwrap()[SoilKind::Clay.index()];
    let swept = 128 * 10_000 * rho;
    assert!(carried.ticks(SoilKind::Clay) <= swept && carried.ticks(SoilKind::Clay) + 128 * rho >= swept);
    assert_eq!(carried.total(), carried.ticks(SoilKind::Clay));
    // Poured, every tick lands back on the ground.
    let pour = bucket.pour(&mut w, u64::MAX);
    assert_eq!(bucket.load().soil().total(), 0);
    commit(&mut terrain, &mut w, &mut bucket, pour);
    for _ in 0..240 {
        commit(&mut terrain, &mut w, &mut bucket, Vec::new());
    }
    assert!(terrain.world().parcels().is_empty());
    assert_eq!(terrain.world().total(), carried);
}
