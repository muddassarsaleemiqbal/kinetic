//! A blade's pile push is Coulomb's sliding friction on the loose soil within its reach, and the pile it shoves stays
//! loose ground, every tick of it, ahead of the face.
//!
//! A 2 m blade, its mouldboard 1 m tall, stands just behind a 1 cm layer of loose sand 0.75 m by 1.5 m, its edge a
//! unit above the ground so it cuts no bank. By hand, the push on its first step is `m g tan φ`, `φ` sand's repose
//! angle and `m` the layer's mass (`terrain.md` §4.2 B; Coulomb 1785). Driven 3 m at 1 m/s by an ideal drive, it
//! leaves no loose soil behind its face along its width, and the ground holds every tick it was given.

use kn_math::DVec3;
use kn_physics::{BodyDesc, ExternalKind, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{SoilKind, TICK};
use kn_terrain_world::{CELL, CellPos, MacroMap, SnowCover, Strata};
use kn_units::{KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, Radians, Seconds};

use super::Blade;
use crate::cutter::centre;

const DT: Seconds = Seconds::new(1.0 / 240.0);

#[test]
fn a_blade_pushes_its_pile_by_coulomb_and_leaves_nothing_behind_it() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
    // 1 cm of loose sand (1,500 kg/m³ loose would be 234 g a cell; the count is what matters, not the depth).
    let per_cell = 375_000u32;
    let mut layer = Vec::new();
    for z in 2..14 {
        for x in 2..8 {
            let sub = u32::try_from(layer.len()).unwrap();
            layer.push(Commit {
                body: 0,
                sub,
                edit: Edit::Deposit { cell: CellPos::new(x, z), kind: SoilKind::Sand, ticks: per_cell },
            });
        }
    }
    let given = 72 * u64::from(per_cell);
    let _ = terrain.step(layer, &Weather::default(), DT);
    let mut w = World::new(Settings::default());
    let g = w.settings().gravity.length();
    // The body's front face at x = -0.01, its edge 40 µm up, from z = 0 to z = 2.
    let start = DVec3::new(-0.51, 0.5 + 40e-6, 1.0);
    let body = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(1.0, 1.0, 2.0)), Material::STEEL, Pose::at(start)))
        .unwrap();
    let ends = [DVec3::new(0.5, -0.5, -1.0), DVec3::new(0.5, -0.5, 1.0)];
    let mut b = Blade::new(&mut w, (body, 3), ends, Radians::new(55f64.to_radians()), Meters::new(1.0)).unwrap();
    let row = |w: &mut World, force: DVec3, moment: DVec3, rate: f64| {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap()
    };
    let drive = row(&mut w, DVec3::X, DVec3::ZERO, 1.0);
    for (force, moment) in [
        (DVec3::Y, DVec3::ZERO),
        (DVec3::Z, DVec3::ZERO),
        (DVec3::ZERO, DVec3::X),
        (DVec3::ZERO, DVec3::Y),
        (DVec3::ZERO, DVec3::Z),
    ] {
        let _ = row(&mut w, force, moment, 0.0);
    }
    // At rest it pushes nothing; set moving at the drive's speed, its first push is the layer's friction.
    assert!(b.prepare(&mut w, terrain.world()));
    assert_eq!(b.push(), 0.0);
    w.step();
    let _ = b.commits(&w, terrain.world());
    let _ = terrain.step(Vec::new(), &Weather::default(), DT);
    assert!(b.prepare(&mut w, terrain.world()));
    let m = TICK.value() * f64::from(u32::try_from(given).unwrap());
    let want = m * g * libm::tan(SoilKind::Sand.params().repose.value());
    assert!((b.push() - want).abs() < 1e-9 * want, "pushed {} against {want}", b.push());
    for _ in 0..720 {
        w.step();
        let commits = b.commits(&w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), DT);
        for (_, mut soil) in terrain.take_cut() {
            assert!(b.fill(&mut soil));
        }
        assert!(b.prepare(&mut w, terrain.world()));
    }
    assert!(w.set_external_row(drive, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }));
    let face = w.pose(body).unwrap().position.x + 0.5;
    // 721 steps at 1 m/s from x = -0.01.
    assert!((face - (721.0 / 240.0 - 0.01)).abs() < 1e-6, "the face stopped at {face}");
    assert_eq!(terrain.world().total().ticks(SoilKind::Sand), given);
    assert_eq!(terrain.world().dug().unwrap().total(), 0);
    // Along the blade's width, nothing behind its face.
    for z in 1..15 {
        for x in -8..23 {
            let cell = CellPos::new(x, z);
            let behind = (f64::from(i32::try_from(x).unwrap()) + 0.5) * CELL.value() < face;
            assert!(!behind || terrain.world().loose_ticks(cell).iter().all(|&n| n == 0), "soil left at {cell:?}");
        }
    }
    // Backing away 1 m, it shoves nothing.
    assert!(w.set_external_row(drive, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: -1.0 }));
    for _ in 0..240 {
        w.step();
        let commits = b.commits(&w, terrain.world());
        assert!(commits.iter().all(|c| !matches!(c.edit, Edit::Shift { .. })), "shoved while backing");
        let _ = terrain.step(commits, &Weather::default(), DT);
        assert!(b.prepare(&mut w, terrain.world()));
        assert_eq!(b.push(), 0.0);
    }
}

/// A blade 2 m wide drawn 3 m at 2 m/s through 150 mm of snow at 100 kg/m³, its edge 40 mm over the
/// ground, leaves 40 mm behind it and pushes the rest, every tick of it. The snow is pushed at Reece's cut of it and the pile's
/// friction: past the pile's own weight times the tangent of its 38° repose.
#[test]
fn a_blade_clears_the_snow_down_to_its_edge() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
    let banks = (0u32..).zip([(-16, 16), (16, 16), (-16, -16), (16, -16), (48, 16), (48, -16)]);
    let made =
        banks.map(|(sub, (x, z))| Commit { body: 0, sub, edit: Edit::Bank { cell: CellPos::new(x, z), units: 0 } });
    let _ = terrain.step(made.collect(), &Weather::default(), DT);
    let fresh = SnowCover::new(KilogramsPerSquareMeter::new(15.0), KilogramsPerCubicMeter::new(100.0));
    let lay = |x: i64, z: i64| (0..32).flat_map(move |i| (0..32).map(move |j| CellPos::new(x + i, z + j)));
    terrain.lay_weather(|key, patch| lay(key.origin().x, key.origin().z).for_each(|c| patch.set_snow(c, fresh)));
    let lain = |t: &Terrain| {
        let cells = (-32..64).flat_map(|x| (-32..32).map(move |z| CellPos::new(x, z)));
        cells.map(|c| t.world().snow(c).mass().value()).sum::<f64>() * CELL.value() * CELL.value()
    };
    let before = lain(&terrain);
    let mut w = World::new(Settings::default());
    let start = DVec3::new(-0.51, 0.54, 1.0);
    let shape = Shape::cuboid(DVec3::new(1.0, 1.0, 2.0));
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let ends = [DVec3::new(0.5, -0.5, -1.0), DVec3::new(0.5, -0.5, 1.0)];
    let mut b = Blade::new(&mut w, (body, 3), ends, Radians::new(55f64.to_radians()), Meters::new(1.0)).unwrap();
    let held = [(DVec3::X, DVec3::ZERO, 2.0), (DVec3::Y, DVec3::ZERO, 0.0), (DVec3::Z, DVec3::ZERO, 0.0)];
    let turns = [DVec3::X, DVec3::Y, DVec3::Z].map(|m| (DVec3::ZERO, m, 0.0));
    for (force, moment, rate) in held.into_iter().chain(turns) {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap();
    }
    for _ in 0..360 {
        assert!(b.prepare(&mut w, terrain.world()));
        w.step();
        let commits = b.commits(&w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), DT);
    }
    let snow = |x: i64, z: i64| terrain.world().snow(CellPos::new(x, z)).mm;
    assert_eq!([snow(10, 8), snow(10, 14), snow(10, 20), snow(40, 8)], [40, 40, 150, 150]);
    let pushed = TICK.value() * f64::from(u32::try_from(terrain.world().total().ticks(SoilKind::Snow)).unwrap());
    let cleared = before - lain(&terrain);
    assert!((pushed - cleared).abs() < 1e-3 && cleared > 60.0, "{pushed} kg of {cleared}");
    let least = pushed * w.settings().gravity.length() * libm::tan(38f64.to_radians());
    assert!(b.cutter().draft(&w).value() > 0.5 * least, "{:?} against {least}", b.cutter().draft(&w));
}

/// A blade 4 m wide turned by `turn` from square to its way, driven along +x over a handful of loose sand in front of its
/// middle for `far` metres: how far the sand's middle went, `[x, z]`.
fn cast(turn: f64, far: f64) -> [f64; 2] {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
    let layer = (0u32..).zip((0..2).flat_map(|x| (0..2).map(move |z| CellPos::new(x, z))));
    let sand = layer.map(|(sub, cell)| Commit {
        body: 0,
        sub,
        edit: Edit::Deposit { cell, kind: SoilKind::Sand, ticks: 750_000 },
    });
    let _ = terrain.step(sand.collect(), &Weather::default(), DT);
    let middle = |t: &Terrain| {
        let (mut sum, mut at) = (0.0, [0.0; 2]);
        for (x, z) in (-10..80).flat_map(|x| (-40..60).map(move |z| (x, z))) {
            let cell = CellPos::new(x, z);
            let n = f64::from(t.world().loose_ticks(cell)[SoilKind::Sand.index()]);
            sum += n;
            at = [at[0] + n * centre(cell).x, at[1] + n * centre(cell).z];
        }
        at.map(|a| a / sum)
    };
    let before = middle(&terrain);
    let mut w = World::new(Settings::default());
    let rotation = kn_math::DQuat::from_rotation_y(-turn);
    let start = DVec3::new(0.125, 0.5 + 40e-6, 0.125) - rotation * DVec3::X * 0.7;
    let shape = Shape::cuboid(DVec3::new(1.0, 1.0, 4.0));
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(start, rotation))).unwrap();
    let ends = [DVec3::new(0.5, -0.5, -2.0), DVec3::new(0.5, -0.5, 2.0)];
    let mut b = Blade::new(&mut w, (body, 3), ends, Radians::new(55f64.to_radians()), Meters::new(1.0)).unwrap();
    let held = [(DVec3::X, DVec3::ZERO, 1.0), (DVec3::Y, DVec3::ZERO, 0.0), (DVec3::Z, DVec3::ZERO, 0.0)];
    let turns = [DVec3::X, DVec3::Y, DVec3::Z].map(|m| (DVec3::ZERO, m, 0.0));
    for (force, moment, rate) in held.into_iter().chain(turns) {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap();
    }
    let mut steps = 0.0;
    while steps < far * 240.0 {
        assert!(b.prepare(&mut w, terrain.world()));
        w.step();
        let commits = b.commits(&w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), DT);
        steps += 1.0;
    }
    let after = middle(&terrain);
    [after[0] - before[0], after[1] - before[1]]
}

/// The soil goes off the way the blade drives by its turn less the sand's friction on steel, 20°, and not at all where that is
/// more (Coulomb's friction along the face).
#[test]
fn an_angled_blade_casts_its_soil_aside() {
    for (turn, by) in [(0.0, 0.0), (15.0, 0.0), (30.0, 10.0), (45.0, 25.0), (-45.0, -25.0)] {
        let [x, z] = cast(f64::to_radians(turn), 2.0);
        let went = (z / x).atan().to_degrees();
        assert!((went - by).abs() < 2.0, "turned {turn}°, the sand goes at {went}°, not {by}°");
    }
}
