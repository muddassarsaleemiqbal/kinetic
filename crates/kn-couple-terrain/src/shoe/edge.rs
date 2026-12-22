//! A machine on four pads beside a trench (`terrain.md` §4.3, edge failure under load): the ground under it gives way
//! at the edge and it tips in, and it stands further back or behind sheet piles.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, Shore, Strata};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use super::Shoe;

const PER_METER: i64 = 25_000;
/// The machine's body, m, and its mass, kg: a loaded lorry's bulk on outriggers.
const SIZE: DVec3 = DVec3::new(3.0, 1.0, 4.0);
const MASS: f64 = 24_000.0;
/// Its pads' side, m, and their middles' distance from its own along x and z.
const PAD: f64 = 0.6;
const OUT: DVec3 = DVec3::new(1.2, 0.0, 1.6);

/// The machine set down with its near pads' outer edges `back` metres from a trench a metre deep in loam, which
/// stands so by itself, `plated` with sheet
/// piles down its near face or not: how far it leans towards the trench after three seconds, rad, and how far its middle
/// has gone down, m.
fn stood(back: f64, plated: bool) -> (f64, f64) {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 6 * PER_METER)])));
    let dug = (-40..40).flat_map(|z| (0..12).map(move |x| CellPos::new(x, z))).zip(0u32..);
    let depth = i32::try_from(-PER_METER).unwrap();
    let commits = dug.map(|(cell, sub)| Commit { body: 9, sub, edit: Edit::Bank { cell, units: depth } }).collect();
    if plated {
        let along = |z: f64| [Meters::new(0.0), Meters::new(z)];
        let plate = Shore { ends: [along(-5.0), along(5.0)], foot: Meters::new(-2.0), top: Meters::new(0.0) };
        terrain.set_shores(vec![plate]);
    }
    let h = Seconds::new(world.settings().step.value());
    let _ = terrain.step(commits, &Weather::default(), h);
    let material =
        Material { density: KilogramsPerCubicMeter::new(MASS / (SIZE.x * SIZE.y * SIZE.z)), ..Material::STEEL };
    let at = Pose::new(DVec3::new(-back - 0.5 * PAD - OUT.x, 0.5 * SIZE.y, 0.0), DQuat::IDENTITY);
    let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(SIZE), material, at)).unwrap();
    let mut pads: Vec<Shoe> = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
        .into_iter()
        .zip(1u32..)
        .map(|((x, z), id)| {
            let foot = DVec3::new(x * OUT.x, -0.5 * SIZE.y, z * OUT.z);
            Shoe::new(&mut world, (body, id), foot, [Meters::new(PAD); 2]).unwrap()
        })
        .collect();
    let start = world.pose(body).unwrap().position.y;
    for _ in 0..720 {
        for p in &mut pads {
            assert!(p.prepare(&mut world, terrain.world()));
        }
        world.step();
        let commits: Vec<Commit> = pads.iter_mut().flat_map(|p| p.commits(&world, terrain.world())).collect();
        let _ = terrain.step(commits, &Weather::default(), h);
    }
    let pose = world.pose(body).unwrap();
    // Its own x axis drops towards the trench.
    (-(pose.rotation * DVec3::X).y.asin(), start - pose.position.y)
}

#[test]
fn a_machine_at_a_trenchs_edge_tips_in() {
    let (near, down) = stood(0.15, false);
    let (far, settled) = stood(2.5, false);
    let (held, _) = stood(0.15, true);
    eprintln!(
        "leans {near:.3} rad at the edge, down {down:.2} m; {far:.4} at 2.5 m, down {settled:.3}; {held:.4} plated"
    );
    assert!(near > 0.15 && down > 0.2, "{near}, {down}");
    assert!(far.abs() < 0.02, "{far}");
    assert!(held.abs() < 0.02, "{held}");
}
