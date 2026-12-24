//! A rigid wheel rolling over loam: Bekker's sinkage and compaction resistance, and a second wheel in its rut.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Ahead, Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Footing, SoilKind, capacity, wetted};
use kn_terrain_world::{CellPos, GRAVITY, MacroMap, PatchKey, SnowCover, Strata, UNIT};
use kn_units::{KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, Pascals, PascalsPerMeter, Radians, Seconds};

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
    rig_along(w, x, id, DVec3::X)
}

/// [`rig`] driven along `heading`, level.
fn rig_along(w: &mut World, x: f64, id: u32, heading: DVec3) -> Rig {
    let material = Material { density: KilogramsPerCubicMeter::new(100.0), ..Material::STEEL };
    let at = DVec3::new(x, RADIUS, LANE);
    let body = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.3)), material, Pose::at(at))).unwrap();
    let wheel = Shoe::wheel(w, (body, id), DVec3::ZERO, [Meters::new(RADIUS), Meters::new(WIDTH)]).unwrap();
    let side = [RowSide::Body { body, force: heading, point: at, moment: DVec3::ZERO }];
    let drive = w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: SPEED }).unwrap();
    Rig { body, wheel, drive }
}

/// Bekker's load for a rolling rigid wheel sunk `z`: `W = b √(2 r z) (3 − n) k z^n / 3` (Wong 2008, eq. 4.4).
fn load(z: f64) -> f64 {
    load_on(SoilKind::Loam, z)
}

/// [`load`] on dry `kind`.
fn load_on(kind: SoilKind, z: f64) -> f64 {
    let law = wetted(kind, 0.0);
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
            commits.extend(r.wheel.commits(w, terrain.world()));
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

/// Through 150 mm of snow at 100 kg/m³ the leader treads it to 27 mm at 550 and meets, on top of the loam's resistance,
/// Bekker's work of the 123 mm it falls, `b k z^2.5 / 2.5` with `k = 6.5 / b + 130 √(0.25 / b)` kN/m^3.5 (Reece's width correction):
/// its follower rolls in the track and pays nothing for it.
#[test]
fn a_rigid_wheel_treads_the_snow_down_and_its_follower_rolls_in_the_track() {
    let mut w = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let fresh = SnowCover::new(KilogramsPerSquareMeter::new(15.0), KilogramsPerCubicMeter::new(100.0));
    for x in -2..4 {
        let key = PatchKey::of(CellPos::new(32 * x, 0));
        terrain.make(key);
        terrain.make(PatchKey::of(CellPos::new(32 * x, -1)));
    }
    terrain.lay_weather(|key, patch| {
        let o = key.origin();
        (0..32).for_each(|x| (0..32).for_each(|z| patch.set_snow(CellPos::new(o.x + x, o.z + z), fresh)));
    });
    let mut rigs = [rig(&mut w, 0.0, 1), rig(&mut w, -1.5, 2)];
    let [(drive, sunk), (follower, _)] = run(&mut w, &mut terrain, &mut rigs, 960)[..] else { panic!() };
    let snow = WIDTH * (6.5e3 / WIDTH + 130.0e3 * libm::sqrt(0.25 / WIDTH)) * libm::pow(0.123, 2.5) / 2.5;
    let want = compaction(sunk) + snow;
    println!("{drive:.1} N for {want:.1} N, {snow:.1} of it the snow's");
    assert!((drive - want).abs() < 0.02 * want, "drive {drive} against {want}");
    assert!(follower.abs() < 0.02 * drive, "follower's drive {follower} against {drive}");
}

/// A wheel steered 30° off its body's heading and driven along its steered heading rolls as one unsteered and driven
/// along its body's: it sinks to Bekker's 3 cm within 2 %, its drive meets Bekker's compaction resistance within 2 %,
/// and its sideways shear holds nothing, under 1 % of the drive (Wong 2008, §4.1: the wheel's own plane is the one its
/// resistance acts in).
#[test]
fn a_steered_wheel_rolls_along_its_own_heading() {
    let mut w = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let angle = 30f64.to_radians();
    let heading = DVec3::new(libm::cos(angle), 0.0, -libm::sin(angle));
    let mut rigs = [rig_along(&mut w, 0.0, 1, heading)];
    rigs[0].wheel.steer(Radians::new(angle));
    let [(drive, sunk)] = run(&mut w, &mut terrain, &mut rigs, 960)[..] else { panic!() };
    assert!((sunk - SINK).abs() < 0.02 * SINK, "sank {sunk}");
    let want = compaction(sunk);
    assert!((drive - want).abs() < 0.02 * want, "drive {drive} against {want}");
    let shear = rigs[0].wheel.shear(&w).unwrap().value();
    assert!(shear.abs() < 0.01 * drive, "shear {shear} against {drive}");
}

/// A rigid wheel loaded past what the soil carries at Bekker's sinkage, where the virgin pressure `(3 − n) p(z) / 3`
/// passes the bearing capacity `q_u(D)`, sinks until its chord carries the load at `q_u`, `b √(2 r z) q_u(D) = W`
/// (Bekker 1956; Wong 2008, §4.1, eq. 4.4, its mean pressure capped by Terzaghi's `q_u`, Das 2010, ch. 3), and stops
/// there: on fresh ground, and on ground pressed flat at 80 kPa, where Bekker's depth is measured from the datum that
/// pressure leaves and Terzaghi's from the ground beside. `D` is the mean depth of the wheel's front arc under that
/// ground, a third of `z` over its lowest point (issue #137), so the soil must be one whose plate pressure outgrows the
/// surcharge `γ D N_q s_q`: on dry silt (`n` = 0.55) the virgin pressure passes `q_u(D)` within a few centimetres,
/// where on loam it would not until 10 cm. Loaded for Bekker's 6 cm, `W` = 10.9 kN, it sinks to about 9 cm. Its depth
/// is steady to a 40 µm unit over the last 60 steps, though the berms it pushes up slide back into its rut.
#[test]
fn a_rigid_wheel_past_the_bearing_capacity_sinks_until_its_chord_carries_the_load() {
    for pressed in [false, true] {
        let mut w = World::new(Settings::default());
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Silt, 125_000)])));
        let at = Pascals::new(80e3);
        let datum = if pressed {
            let cells = (-4..12).flat_map(|z| (-20..40).map(move |x| CellPos::new(x, z)));
            let edits = cells.map(|cell| Edit::Press { cell, floor: 0, pressure: at, berms: [cell, cell], right: 0 });
            let commits =
                edits.enumerate().map(|(n, edit)| Commit { body: 0, sub: u32::try_from(n).unwrap(), edit }).collect();
            let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
            wetted(SoilKind::Silt, 0.0).sinkage(Meters::new(WIDTH), at).value()
        } else {
            0.0
        };
        let mut rigs = [rig(&mut w, 0.0, 1)];
        let weight = 100.0 * 0.027 * -w.settings().gravity.y;
        let heavy = load_on(SoilKind::Silt, 0.06);
        let mut depths = Vec::new();
        for k in 0..480u32 {
            let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (f64::from(k) / 240.0).min(1.0));
            let r = &mut rigs[0];
            let centre = w.pose(r.body).unwrap().position;
            w.apply_force(r.body, DVec3::Y * -(ramp * heavy - weight).max(0.0), centre);
            assert!(r.wheel.prepare(&mut w, terrain.world()));
            w.step();
            let commits = r.wheel.commits(&w, terrain.world());
            if k >= 420 {
                depths.push(datum - (w.pose(r.body).unwrap().position.y - RADIUS));
            }
            let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
        }
        let (lo, hi) = depths.iter().fold((f64::MAX, f64::MIN), |(a, b), &d| (a.min(d), b.max(d)));
        assert!(hi - lo < 4e-5, "still sinking, pressed {pressed}: {lo} to {hi}");
        let soil = SoilKind::Silt.params();
        let footing = Footing::new(Meters::new(WIDTH), Meters::new(libm::sqrt(2.0 * RADIUS * hi)));
        let gamma = PascalsPerMeter::new(soil.bank_density.value() * GRAVITY);
        let under = Meters::new(hi - hi / 3.0 - datum);
        let q_u = capacity(&footing, under, soil.cohesion, soil.friction, gamma).value();
        let law = wetted(SoilKind::Silt, 0.0);
        let virgin = (3.0 - law.n) / 3.0 * law.pressure(Meters::new(WIDTH), Meters::new(hi)).value();
        assert!(virgin > q_u, "not past the bearing capacity: {virgin} against {q_u}");
        let carried = WIDTH * libm::sqrt(2.0 * RADIUS * hi) * q_u;
        assert!((carried - heavy).abs() < 0.02 * heavy, "pressed {pressed}: sank {hi}, carries {carried} of {heavy}");
    }
}

/// A rigid wheel pressing a rut through 0.1 m of wet loam into the wet clay under it leaves ground whose virgin datum,
/// read by a wheel standing beside the rut on the loam, is where the ground stood before it was pressed, within a
/// millimetre (the memory's rounding, 0.021 % of the pressure, over the clay's exponent `n = 0.11`, and a 40 µm unit):
/// each cell's remembered pressure is read back through the law of the soil that carried it (Bekker 1969; Wong 2008,
/// Table 2.3). Read through the loam's law, `z = (p / k)^(1 / n)` with its `n = 0.2`, the clay's 91 kPa reads 17 m.
#[test]
fn a_rut_pressed_into_the_clay_under_a_loam_reads_its_datum_where_the_ground_stood() {
    let wet = 225;
    let mut w = World::new(Settings::default());
    let strata = Strata::new(&[(SoilKind::Loam, 2_500), (SoilKind::Clay, 125_000)]);
    let mut terrain = Terrain::new(MacroMap::flat(0, strata).with_moisture(wet));
    let mut rigs = [rig(&mut w, 0.0, 1)];
    let clay = wetted(SoilKind::Clay, f64::from(wet) / 255.0);
    let b = Meters::new(WIDTH);
    let heavy =
        WIDTH * libm::sqrt(2.0 * RADIUS * 0.2) * (3.0 - clay.n) / 3.0 * clay.pressure(b, Meters::new(0.2)).value();
    let weight = 100.0 * 0.027 * -w.settings().gravity.y;
    for k in 0..960u32 {
        let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (f64::from(k) / 240.0).min(1.0));
        let r = &mut rigs[0];
        let centre = w.pose(r.body).unwrap().position;
        w.apply_force(r.body, DVec3::Y * -(ramp * heavy - weight).max(0.0), centre);
        assert!(r.wheel.prepare(&mut w, terrain.world()));
        w.step();
        let commits = r.wheel.commits(&w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
    }
    let ground = terrain.world();
    for x in [2.0, 2.2, 2.4, 2.6, 2.8] {
        let at = DVec3::new(x, 0.0, LANE);
        let cell = CellPos::under(Meters::new(x), Meters::new(LANE));
        let floor = f64::from(i32::try_from(ground.solid_units(cell)).unwrap()) * UNIT.value();
        assert!(floor < -0.1, "the rut at {x} is not in the clay: {floor}");
        for Ahead { datum, .. } in kn_terrain::ground_ahead(ground, (at, DVec3::Z), Meters::new(WIDTH)) {
            assert!(datum.value().abs() < 1e-3, "the datum at {x} reads {datum:?}, the rut's floor {floor}");
        }
    }
}

/// A rigid wheel pressed to 6 cm by a heavy load and then rolled on at the load for 3 cm climbs back to 3 cm within 3 %
/// on the fresh ground ahead of it (issue #127): the loam it rolls onto yields only as far as its load presses it, so
/// its front arc rides up onto that loam (Bekker 1969; Wong 2008, §4.1: a rolling wheel's sinkage is set by its load
/// on the ground it meets, not by how deep it once was). The soil it has passed over keeps its rut: rigid unloading.
#[test]
fn a_wheel_pressed_deeper_than_its_load_needs_climbs_back_on_fresh_ground() {
    let mut w = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let mut rigs = [rig(&mut w, 0.0, 1)];
    let weight = 100.0 * 0.027 * -w.settings().gravity.y;
    let (heavy, light) = (load(2.0 * SINK), load(SINK));
    let (mut deepest, mut depths) = (0.0_f64, Vec::new());
    for k in 0..1440u32 {
        // Up to the heavy load over the first second, held a second, down to the light one over the next.
        let half = |t: f64| 0.5 - 0.5 * libm::cos(core::f64::consts::PI * t.clamp(0.0, 1.0));
        let t = f64::from(k) / 240.0;
        let applied = half(t) * heavy - half(t - 2.0) * (heavy - light);
        let r = &mut rigs[0];
        let centre = w.pose(r.body).unwrap().position;
        w.apply_force(r.body, DVec3::Y * -(applied - weight).max(0.0), centre);
        assert!(r.wheel.prepare(&mut w, terrain.world()));
        w.step();
        let commits = r.wheel.commits(&w, terrain.world());
        let depth = -(w.pose(r.body).unwrap().position.y - RADIUS);
        deepest = deepest.max(depth);
        if k >= 1380 {
            depths.push(depth);
        }
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
    }
    let sunk = depths.iter().sum::<f64>() / 60.0;
    eprintln!("pressed to {deepest:.4} m, rolled on at the lighter load to {sunk:.4} m against {SINK} m");
    assert!(deepest > 1.9 * SINK, "never pressed deep: {deepest}");
    assert!((sunk - SINK).abs() < 0.03 * SINK, "rolled on at {sunk} m against Bekker's {SINK} m");
}
