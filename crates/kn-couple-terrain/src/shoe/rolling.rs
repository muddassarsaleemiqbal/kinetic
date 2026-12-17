//! A rigid wheel rolling over loam: Bekker's sinkage and compaction resistance, and a second wheel in its rut.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{SoilKind, wetted};
use kn_terrain_world::{MacroMap, Strata};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use super::Shoe;

/// The wheel: 0.5 m radius, 0.3 m wide, rolling at 1 m/s along the lane `z = 0.5`.
const RADIUS: f64 = 0.5;
const WIDTH: f64 = 0.3;
const SPEED: f64 = 1.0;
const LANE: f64 = 0.5;
/// The sinkage the load is chosen for.
const SINK: f64 = 0.03;

/// A light block centred on the wheel's axle, so neither its weight nor the load nor the ground's force through the
/// axle turns it, driven along `x` at [`SPEED`] by a row as stiff as an ideal drive.
struct Rig {
    body: BodyId,
    wheel: Shoe,
    drive: ExternalRowId,
}

fn rig(w: &mut World, x: f64, id: u32) -> Rig {
    let material = Material { density: KilogramsPerCubicMeter::new(100.0), ..Material::STEEL };
    let at = DVec3::new(x, RADIUS, LANE);
    let body = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.3)), material, Pose::at(at))).unwrap();
    let wheel = Shoe::wheel(w, (body, id), DVec3::ZERO, [Meters::new(RADIUS), Meters::new(WIDTH)]).unwrap();
    let side = [RowSide::Body { body, force: DVec3::X, point: at, moment: DVec3::ZERO }];
    let drive = w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: SPEED }).unwrap();
    Rig { body, wheel, drive }
}

/// Bekker's load for a rolling rigid wheel sunk `z`: `W = b √(2 r z) (3 − n) k z^n / 3` (Wong 2008, eq. 4.4).
fn load(z: f64) -> f64 {
    let law = wetted(SoilKind::Loam, 0.0);
    let b = Meters::new(WIDTH);
    WIDTH * libm::sqrt(2.0 * RADIUS * z) * (3.0 - law.n) / 3.0 * law.pressure(b, Meters::new(z)).value()
}

/// Bekker's compaction resistance at sinkage `z`: `b k z^(n+1) / (n + 1)` (Wong 2008, eq. 2.49).
fn compaction(z: f64) -> f64 {
    let law = wetted(SoilKind::Loam, 0.0);
    WIDTH * law.modulus(Meters::new(WIDTH)) * libm::pow(z, law.n + 1.0) / (law.n + 1.0)
}

/// Runs the rigs for `steps`, the load ramped over the first 240 steps by a half cosine (its rate zero at both ends, so
/// the wheel comes to its depth without the overshoot a sudden stop would press into rigid-plastic soil); the drive
/// forces and sinkages, averaged over the last 60.
fn run(w: &mut World, terrain: &mut Terrain, rigs: &mut [Rig], steps: u32) -> Vec<(f64, f64)> {
    let weight = 100.0 * 0.027 * -w.settings().gravity.y;
    let mut sums = vec![(0.0, 0.0); rigs.len()];
    for k in 0..steps {
        let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (f64::from(k) / 240.0).min(1.0));
        let mut commits = Vec::new();
        for r in rigs.iter_mut() {
            let at = w.pose(r.body).unwrap().position;
            w.apply_force(r.body, DVec3::Y * -(ramp * load(SINK) - weight).max(0.0), at);
            assert!(r.wheel.prepare(w, terrain.world()));
        }
        w.step();
        for (r, s) in rigs.iter_mut().zip(&mut sums) {
            commits.extend(r.wheel.commits(w));
            if k >= steps - 60 {
                s.0 += w.external_row_force(r.drive).unwrap() / 60.0;
                s.1 += -(w.pose(r.body).unwrap().position.y - RADIUS) / 60.0;
            }
        }
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
    }
    sums
}

/// A rigid wheel rolling at a steady 1 m/s under Bekker's load for 3 cm settles at 3 cm within 2 %, and its drive
/// meets Bekker's compaction resistance at the sinkage it settles at, within 2 % (Bekker 1956; Wong, *Theory of Ground
/// Vehicles*, 2008, §4.1). A second wheel under the same load, 1.5 m behind, rolls in the first's rut: it sinks no
/// deeper than a 40 µm unit and the memory's step allow, and meets under 2 % of the leader's resistance (Holm 1969: the
/// ground it reloads has already yielded).
#[test]
fn a_rigid_wheel_sinks_and_resists_as_bekker_says_and_its_follower_rides_in_the_rut() {
    let mut w = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let mut rigs = [rig(&mut w, 0.0, 1), rig(&mut w, -1.5, 2)];
    let [(drive, sunk), (follower, trailing)] = run(&mut w, &mut terrain, &mut rigs, 960)[..] else { panic!() };
    assert!((sunk - SINK).abs() < 0.02 * SINK, "sank {sunk}");
    let want = compaction(sunk);
    assert!((drive - want).abs() < 0.02 * want, "drive {drive} against {want}");
    assert!(trailing - sunk < 4e-5 + 0.000_25 * sunk, "follower sank {trailing} against {sunk}");
    assert!(follower.abs() < 0.02 * drive, "follower's drive {follower} against {drive}");
    let world = terrain.world();
    assert_eq!(Some(world.total()), world.dug());
}
