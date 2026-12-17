use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{Footing, SoilKind, capacity, wetted};
use kn_terrain_world::{GRAVITY, MacroMap, Strata};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, PascalsPerMeter, Seconds};

use super::Shoe;

/// Units in a metre: 1 m / 40 µm.
const PER_METER: i64 = 25_000;
/// The patch's side, four cells.
const SIDE: f64 = 0.5;
/// The block's height and density: light beside the load pressed on it.
const HEIGHT: f64 = 0.1;
const DENSITY: f64 = 100.0;

fn loam() -> Terrain {
    Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * PER_METER)])))
}

/// A block standing on its shoe, the patch centred over four by four cells at (0.5, 0, 0.5).
fn block() -> (World, BodyId, Shoe) {
    let mut w = World::new(Settings::default());
    let material = Material { density: KilogramsPerCubicMeter::new(DENSITY), ..Material::STEEL };
    let shape = Shape::cuboid(DVec3::new(SIDE, HEIGHT, SIDE));
    let at = DVec3::new(0.5, 0.5 * HEIGHT, 0.5);
    let body = w.add_body(&BodyDesc::dynamic(shape, material, Pose::at(at))).unwrap();
    let shoe = Shoe::new(&mut w, (body, 1), DVec3::Y * (-0.5 * HEIGHT), [Meters::new(SIDE); 2]).unwrap();
    (w, body, shoe)
}

fn step(w: &mut World, shoe: &mut Shoe, terrain: &mut Terrain) {
    assert!(shoe.prepare(w, terrain.world()));
    w.step();
    let commits = shoe.commits(w, terrain.world());
    let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
}

/// Dry loam's bearing capacity under the patch at the surface (Terzaghi–Vesić, `kn-terrain-soil`).
fn bearing() -> f64 {
    let soil = SoilKind::Loam.params();
    let weight = PascalsPerMeter::new(soil.bank_density.value() * GRAVITY);
    let footing = Footing::new(Meters::new(SIDE), Meters::new(SIDE));
    capacity(&footing, Meters::new(0.0), soil.cohesion, soil.friction, weight).value()
}

/// Presses the block down with `push` ramped from `from` to `to` (a half cosine, its rate zero at both ends) over
/// `steps`, then held for `hold`.
fn press(w: &mut World, body: BodyId, shoe: &mut Shoe, terrain: &mut Terrain, (from, to): (f64, f64), steps: u32) {
    for k in 0..steps + 240 {
        let t = (f64::from(k) / f64::from(steps)).min(1.0);
        let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * t);
        let at = w.pose(body).unwrap().position;
        w.apply_force(body, DVec3::Y * -(from + (to - from) * ramp), at);
        step(w, shoe, terrain);
    }
}

/// A light block pressed down by a force ramped over 2 s to a working pressure `p` (the pressure that sinks the
/// 0.5 m patch 5 cm on dry loam, or a third of the bearing capacity if less: Das, *Principles of Foundation
/// Engineering*, 2010, ch. 3) comes to rest at Bekker's sinkage for `p`, `(p / (k_c / b + k_φ))^(1/n)`, within 2 %.
/// Unloaded it stays where it is (rigid unloading); loaded again to `p` it sinks no further than the ground's memory
/// of `p` rounds (0.022 % of the pressure). Every tick of the rut lies in the berms.
#[test]
fn a_shoe_sinks_to_bekkers_depth_stays_unloaded_and_sinks_no_further_on_the_second_pass() {
    let law = wetted(SoilKind::Loam, 0.0);
    let b = Meters::new(SIDE);
    let p = law.pressure(b, Meters::new(0.05)).value().min(bearing() / 3.0);
    let (mut w, body, mut shoe) = block();
    let mut terrain = loam();
    let weight = DENSITY * SIDE * SIDE * HEIGHT * -w.settings().gravity.y;
    let push = p * SIDE * SIDE - weight;
    let sinkage = |w: &World| -(w.pose(body).unwrap().position.y - 0.5 * HEIGHT);
    press(&mut w, body, &mut shoe, &mut terrain, (0.0, push), 480);
    let want = law.sinkage(b, Pascals::new(p)).value();
    let first = sinkage(&w);
    assert!((first - want).abs() < 0.02 * want, "{first} against {want}");
    // Unloaded to its own weight: no rebound.
    press(&mut w, body, &mut shoe, &mut terrain, (push, 0.0), 240);
    let unloaded = sinkage(&w);
    assert!((unloaded - first).abs() < 1e-6, "{unloaded} against {first}");
    // The second pass.
    press(&mut w, body, &mut shoe, &mut terrain, (0.0, push), 480);
    let second = sinkage(&w);
    assert!(second - first < 0.000_25 / law.n * want + 1e-5, "{second} against {first}");
    let world = terrain.world();
    assert_eq!(Some(world.total()), world.dug());
    assert!(world.dug().unwrap().ticks(SoilKind::Loam) > 0);
}

/// Resting under its own weight `W`, the block holds against a sideways push of 0.9 × `A c + W tan φ` (Coulomb's
/// strength of the soil over the patch; Wong, *Theory of Ground Vehicles*, 2008, §2.5) and slides under 1.1 ×.
#[test]
fn a_shoe_holds_sideways_to_the_soils_shear_strength() {
    let soil = SoilKind::Loam.params();
    for (share, slides) in [(0.9, false), (1.1, true)] {
        let (mut w, body, mut shoe) = block();
        let mut terrain = loam();
        let weight = DENSITY * SIDE * SIDE * HEIGHT * -w.settings().gravity.y;
        for _ in 0..240 {
            step(&mut w, &mut shoe, &mut terrain);
        }
        let strength = SIDE * SIDE * soil.cohesion.value() + weight * libm::tan(soil.friction.value());
        let start = w.pose(body).unwrap().position.z;
        for _ in 0..240 {
            // At the patch's centre, so the push tips nothing: one shoe carries no moment.
            let at = w.pose(body).unwrap().transform_point(DVec3::Y * (-0.5 * HEIGHT));
            w.apply_force(body, DVec3::Z * (share * strength), at);
            step(&mut w, &mut shoe, &mut terrain);
        }
        let moved = w.pose(body).unwrap().position.z - start;
        assert_eq!(moved > 1e-3, slides, "{share}: moved {moved}");
        if !slides {
            assert!(moved.abs() < 1e-6, "{share}: moved {moved}");
        }
    }
}

/// A steel block 1 m tall (1.96 t) on the patch, pressed at one and a half times the bearing capacity of 0.2 m of loam
/// over bedrock, punches through the loam and stops on the bedrock (`terrain.md` §6.2: a contact's stroke is the soil
/// left over bedrock, where it stops dead), and stays there: its sinkage no more than the soil's depth, and not moving
/// on over the last 2 s.
/// Measured from the surface alone, the contact's overlap with the bedrock was forgiven every step, and it sank on
/// through the rock by its free motion's travel each step.
#[test]
fn a_shoe_punched_through_its_soil_stops_on_the_bedrock() {
    let mut w = World::new(Settings::default());
    let tall = 1.0;
    let shape = Shape::cuboid(DVec3::new(SIDE, tall, SIDE));
    let body =
        w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.5, 0.5 * tall, 0.5)))).unwrap();
    let mut shoe = Shoe::new(&mut w, (body, 1), DVec3::Y * (-0.5 * tall), [Meters::new(SIDE); 2]).unwrap();
    let depth = 0.2;
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, PER_METER / 5)])));
    let push = 1.5 * bearing() * SIDE * SIDE;
    let sinkage = |w: &World| -(w.pose(body).unwrap().position.y - 0.5 * tall);
    press(&mut w, body, &mut shoe, &mut terrain, (0.0, push), 240);
    let first = sinkage(&w);
    for _ in 0..480 {
        let at = w.pose(body).unwrap().position;
        w.apply_force(body, DVec3::Y * -push, at);
        step(&mut w, &mut shoe, &mut terrain);
    }
    let last = sinkage(&w);
    assert!(first > 0.15, "never punched through: sank {first} m");
    assert!(last <= depth + 1e-3, "sank {last} m through {depth} m of soil");
    assert!((last - first).abs() < 1e-6, "still sinking: {first} then {last}");
}
