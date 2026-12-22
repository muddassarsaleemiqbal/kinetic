//! A pickup in a wet field far from the player (`docs/design/lod-systems.md` §1): its tyres read the ground once a wheel and
//! leave it as it is, and it sinks, slips and bogs as it does near by.

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, Strata};
use kn_units::Seconds;

use super::vehicle::MAKE;
use crate::traction::rolling::{Rolling, standing};

/// What a pickup that rolls on to `kind`, `moisture` of 255 of its pores full, at 3 m/s does with all four wheels turned at
/// `rim` m/s for four seconds: how far it goes, m, how fast it goes at the end, m/s, how deep its tyres end under the field, m,
/// and how many cells it pressed.
fn driven((kind, moisture): (SoilKind, u8), rim: f64, far: bool) -> (f64, f64, f64, usize) {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 125_000)])).with_moisture(moisture));
    let mut world = World::new(Settings::default());
    let dt = world.settings().step.value();
    let pose = standing((0.0, 0.0), MAKE.height().unwrap(), 0.0);
    let mut rig = Rolling::new(&mut world, 1, &MAKE, (pose, 3.0)).unwrap();
    rig.far = far;
    let turning = ExternalKind::Bounded { cap: 1_000.0, slope: 0.0, rate: -rim / rig.wheels[0].radius };
    for wheel in &rig.wheels {
        world.add_external_row(&[RowSide::Joint { joint: wheel.hub, j: DVec3::X }], turning).unwrap();
    }
    for _ in 0..960 {
        rig.steer(&mut world, &MAKE, 0.0).unwrap();
        rig.prepare(&mut world, terrain.world());
        world.step();
        let mut out = Vec::new();
        rig.commits(&world, terrain.world(), &mut out);
        assert!(!far || out.is_empty(), "far away it left {} edits in the field", out.len());
        let _ = terrain.step(out, &Weather::default(), Seconds::new(dt));
    }
    let deep = rig.tyres.iter().map(|t| t.sinkage().value()).sum::<f64>() / 4.0;
    let pressed = (-24..=160)
        .flat_map(|x| (-10..=10).map(move |z| CellPos::new(x, z)))
        .filter(|&c| terrain.world().surface(c) < -1e-3)
        .count();
    let speed = world.velocity(rig.body).unwrap().0.x;
    (world.pose(rig.body).unwrap().position.x, speed, deep, pressed)
}

/// On loam a pickup drives on; on clay with nine tenths of its pores full it slows, spins and digs. Far away both come out as
/// near by, and the field keeps no mark.
#[test]
fn a_far_pickup_bogs_in_a_wet_field_as_a_near_one_does() {
    let (firm, wet) = ((SoilKind::Loam, 89), (SoilKind::Clay, 230));
    let runs: Vec<_> = std::thread::scope(|s| {
        let each = [(firm, false), (firm, true), (wet, false), (wet, true)]
            .map(|(soil, far)| s.spawn(move || driven(soil, 3.3, far)));
        each.into_iter().map(|t| t.join().unwrap()).collect()
    });
    println!("firm near {:.3?}, far {:.3?}; wet near {:.3?}, far {:.3?}", runs[0], runs[1], runs[2], runs[3]);
    let [near, far, stuck, bogged] = runs[..] else { panic!() };
    assert!((far.0 / near.0 - 1.0).abs() < 0.03 && (far.1 / near.1 - 1.0).abs() < 0.05, "{far:?} for {near:?}");
    assert!((far.2 / near.2 - 1.0).abs() < 0.05 && far.3 == 0 && near.3 > 100, "{far:?} for {near:?}");
    // Both have stopped, their wheels spinning in holes as deep as they stand high.
    for run in [stuck, bogged] {
        assert!(run.0 < 7.0 && run.1.abs() < 0.05 && run.2 > 0.35, "{run:?}");
    }
    assert!((bogged.0 - stuck.0).abs() < 1.5 && bogged.3 == 0, "{bogged:?} for {stuck:?}");
}
