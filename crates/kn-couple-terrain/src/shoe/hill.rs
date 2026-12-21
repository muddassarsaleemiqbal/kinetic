//! A rigid wheel and a flat shoe on a hillside: they sink along the ground's normal and leave a rut that lies along the
//! hill (issue #136).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, ExternalKind, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{SoilKind, wetted};
use kn_terrain_world::{CellPos, MACRO_CELLS_PER_TILE, MacroCell, MacroMap, MacroTile, Strata, UNIT};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use super::Shoe;

/// The hill's rise along `x`, one in ten.
const RISE: f64 = 0.1;
const RADIUS: f64 = 0.5;
const WIDTH: f64 = 0.3;
/// The sinkage the loads are chosen for, along the ground's normal.
const SINK: f64 = 0.03;

/// Loam rising one in ten along `x`: 200 mm over each 2 m macro cell.
fn hill() -> Terrain {
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)]));
    let side = MACRO_CELLS_PER_TILE;
    for (tx, tz) in [(-1, -1), (-1, 0), (0, -1), (0, 0)] {
        let mut tile = MacroTile::filled(MacroCell::default());
        for (i, j) in (0..side).flat_map(|i| (0..side).map(move |j| (i, j))) {
            tile.cell_mut(i, j).unwrap().elevation_mm = i32::try_from((tx * side + i) * 200).unwrap();
        }
        map.set_tile(tx, tz, tile);
    }
    Terrain::new(map)
}

/// The hill's height at `x`.
fn ground(x: f64) -> f64 {
    RISE * x
}

/// The unit normal and the direction up the hill.
fn axes() -> (DVec3, DVec3) {
    (DVec3::new(-RISE, 1.0, 0.0).normalize(), DVec3::new(1.0, RISE, 0.0).normalize())
}

/// A light block at `centre` turned with the hill, kept from turning and from sliding across it; what holds it along
/// the hill at `speed`.
fn block(w: &mut World, centre: DVec3, speed: f64) -> (BodyId, kn_physics::ExternalRowId) {
    let material = Material { density: KilogramsPerCubicMeter::new(100.0), ..Material::STEEL };
    let rotation = DQuat::from_rotation_z(libm::atan(RISE));
    let pose = Pose { position: centre, rotation };
    let body = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.3)), material, pose)).unwrap();
    let held = |rate: f64| ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate };
    for moment in [DVec3::X, DVec3::Y, DVec3::Z] {
        let side = [RowSide::Body { body, force: DVec3::ZERO, point: centre, moment }];
        w.add_external_row(&side, held(0.0)).unwrap();
    }
    let side = [RowSide::Body { body, force: axes().1, point: centre, moment: DVec3::ZERO }];
    (body, w.add_external_row(&side, held(speed)).unwrap())
}

/// Pushes `shoe`'s block into the hill along its normal by `load`, ramped over a second, for `steps`; its force along
/// the hill and its centre's height over the hill along the normal, meaned over the last 60.
fn press(
    (w, terrain): (&mut World, &mut Terrain),
    (body, drive): (BodyId, kn_physics::ExternalRowId),
    shoe: &mut Shoe,
    load: f64,
    steps: u32,
) -> (f64, f64) {
    let (normal, _) = axes();
    let (mut force, mut height) = (0.0, 0.0);
    for k in 0..steps {
        let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (f64::from(k) / 240.0).min(1.0));
        let at = w.pose(body).unwrap().position;
        w.apply_force(body, normal * -(ramp * load), at);
        assert!(shoe.prepare(w, terrain.world()));
        w.step();
        let commits = shoe.commits(w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
        if k + 60 >= steps {
            let p = w.pose(body).unwrap().position;
            force += w.external_row_force(drive).unwrap() / 60.0;
            height += (p.y - ground(p.x)) * normal.y / 60.0;
        }
    }
    (force, height)
}

/// A rigid wheel rolled at 1 m/s up and down a hill of one in ten, pressed into it along its normal by Bekker's load
/// for 3 cm, sinks 3 cm along that normal as on the level, within 3 %, and its drive meets Bekker's compaction
/// resistance, `b k z^(n+1) / (n + 1)`, within 5 % (Bekker 1956; Wong, *Theory of Ground Vehicles*, 4th ed., 2008,
/// §4.1, eqs. 2.49 and 4.4: `z` is along the plate's normal), with its own light weight's part along the hill.
#[test]
fn a_rigid_wheel_sinks_along_a_hills_normal_as_on_the_level() {
    let law = wetted(SoilKind::Loam, 0.0);
    let b = Meters::new(WIDTH);
    let load =
        WIDTH * libm::sqrt(2.0 * RADIUS * SINK) * (3.0 - law.n) / 3.0 * law.pressure(b, Meters::new(SINK)).value();
    let compaction = WIDTH * law.modulus(b) * libm::pow(SINK, law.n + 1.0) / (law.n + 1.0);
    for speed in [1.0, -1.0] {
        let mut w = World::new(Settings::default());
        let mut terrain = hill();
        let (normal, _) = axes();
        let start = 8.0 - 2.0 * speed;
        let centre = DVec3::new(start, ground(start), 0.5) + normal * RADIUS;
        let rig = block(&mut w, centre, speed);
        let mut wheel = Shoe::wheel(&mut w, (rig.0, 1), DVec3::ZERO, [Meters::new(RADIUS), b]).unwrap();
        let weight = 100.0 * 0.027 * 9.806_65;
        let (drive, height) = press((&mut w, &mut terrain), rig, &mut wheel, load - weight * normal.y, 960);
        let (sunk, met) = (RADIUS - height, speed * (drive - weight * RISE * normal.y));
        println!("{speed} m/s: sank {sunk} of {SINK}, drive {met} against {compaction}");
        assert!((sunk - SINK).abs() < 0.03 * SINK, "{speed} m/s: sank {sunk}");
        assert!((met - compaction).abs() < 0.05 * compaction, "{speed} m/s: drive {met} against {compaction}");
    }
}

/// A flat shoe 0.5 m square pressed into the hill along its normal by Bekker's load for 3 cm sinks 3 cm along it,
/// within 3 %, and its rut lies along the hill: each cell under it as deep under the ground it was as its neighbours,
/// within a 40 µm unit and the rise a cell's centre is rounded by, where a level floor cut the uphill cells 3.75 cm
/// deeper than the downhill ones. Its cells remember one pressure, within 2 %.
#[test]
fn a_shoes_rut_lies_along_the_hill() {
    let law = wetted(SoilKind::Loam, 0.0);
    let side = Meters::new(0.5);
    let load = 0.25 * law.pressure(side, Meters::new(SINK)).value();
    let mut w = World::new(Settings::default());
    let mut terrain = hill();
    let (normal, _) = axes();
    let half = 0.15;
    let centre = DVec3::new(6.0, ground(6.0), 0.5) + normal * half;
    let rig = block(&mut w, centre, 0.0);
    let mut shoe = Shoe::new(&mut w, (rig.0, 1), DVec3::Y * -half, [side; 2]).unwrap();
    let weight = 100.0 * 0.027 * 9.806_65;
    let (_, height) = press((&mut w, &mut terrain), rig, &mut shoe, load - weight * normal.y, 480);
    let sunk = half - height;
    assert!((sunk - SINK).abs() < 0.03 * SINK, "sank {sunk}");
    let world = terrain.world();
    let cut: Vec<(f64, f64)> = (46..50)
        .flat_map(|x| (2..6).map(move |z| CellPos::new(x, z)))
        .map(|c| {
            let units = world.original_units(c) - world.solid_units(c);
            (f64::from(i32::try_from(units).unwrap()) * UNIT.value(), world.preconsolidation(c).value())
        })
        .collect();
    let range =
        |f: fn(&(f64, f64)) -> f64| cut.iter().map(f).fold((f64::MAX, f64::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)));
    let ((shallow, deep), (least, most)) = (range(|c| c.0), range(|c| c.1));
    println!("cut {shallow} to {deep}, remembering {least} to {most}");
    assert!(deep - shallow < 1e-4, "cut {shallow} m to {deep} m deep");
    assert!((deep - SINK / normal.y).abs() < 0.03 * SINK, "cut {deep}");
    assert!(most < 1.02 * least, "remembers {least} to {most}");
}
