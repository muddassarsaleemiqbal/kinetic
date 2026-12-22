//! A trench box in a trench, against Rankine's pressures by hand.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_terrain::Terrain;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{Bearing, CellPos, GRAVITY, MacroMap, Strata};
use kn_units::{Meters, Newtons, Seconds};

use super::{Plate, Shoring};

const PER_METER: i64 = 25_000;
/// The trench's depth and width, m: it runs along z.
const DEPTH: f64 = 2.0;
const WIDE: f64 = 1.0;

/// `kind` 5 m deep, and a steel box 4 m long in it whose two plates stand along x = 0 and x = `WIDE` down to `DEPTH`, the
/// trench between them then dug, `half` cells each
/// way from its middle.
fn boxed(kind: SoilKind, half: i64) -> (World, Terrain, Shoring, BodyId) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::new(WIDE, 0.8, 0.8));
    let pose = Pose::new(DVec3::new(0.5 * WIDE, -0.5 * DEPTH, 0.0), DQuat::IDENTITY);
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose);
    desc = desc.with_mass(kn_physics::MassProperties {
        mass: kn_units::Kilograms::new(2_000.0),
        inertia: [2_000.0; 3].map(kn_units::KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    let body = world.add_body(&desc).unwrap();
    let plate = |x: f64| Plate {
        top: [DVec3::new(x, 0.5 * DEPTH, -2.0), DVec3::new(x, 0.5 * DEPTH, 2.0)],
        down: DVec3::NEG_Y * DEPTH,
    };
    let shoring = Shoring::new(&world, body, vec![plate(-0.5 * WIDE), plate(0.5 * WIDE)]).unwrap();
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 5 * PER_METER)])));
    terrain.set_shores(shoring.shores(&world));
    let commits = (-half..half)
        .flat_map(|z| (0..8).map(move |x| CellPos::new(x, z)))
        .zip(0u32..)
        .map(|(cell, sub)| kn_terrain::Commit {
            body: 1,
            sub,
            edit: kn_terrain::Edit::Bank { cell, units: i32::try_from(-2 * PER_METER).unwrap() },
        })
        .collect();
    let _ = terrain.step(commits, &kn_terrain::Weather::default(), Seconds::new(1.0 / 240.0));
    (world, terrain, shoring, body)
}

fn run(at: &mut (World, Terrain, Shoring, BodyId), loads: &[Bearing], steps: u32) {
    let (world, terrain, shoring, _) = at;
    for _ in 0..steps {
        let _ = shoring.press(world, terrain.world(), loads);
        world.step();
        terrain.set_shores(shoring.shores(world));
        let commits = loads.iter().zip(0u32..).map(|(l, sub)| kn_terrain::Commit {
            body: 2,
            sub,
            edit: kn_terrain::Edit::Bear { cell: l.cell, load: l.load, breadth: l.breadth },
        });
        let _ = terrain.step(commits.collect(), &kn_terrain::Weather::default(), Seconds::new(1.0 / 240.0));
    }
}

/// The at-rest pressure of `kind` on a plate, `(1 − sin φ) ½ γ H²` a metre, and Rankine's active one, `K_a ½ γ H²`, N.
fn hand(kind: SoilKind) -> (f64, f64) {
    let p = kind.params();
    let sin = p.friction.value().sin();
    let whole = 0.5 * p.bank_density.value() * GRAVITY * DEPTH * DEPTH * 4.0;
    ((1.0 - sin) * whole, (1.0 - sin) / (1.0 + sin) * whole)
}

/// Two clay faces 2 m deep held apart by one stiff box press it from both sides with their pressure at rest, and it stays
/// where it is for ten seconds.
#[test]
fn box_between_two_faces_holds_both() {
    let mut site = boxed(SoilKind::Clay, 20);
    run(&mut site, &[], 2_400);
    let (world, _, shoring, body) = &site;
    let (rest, _) = hand(SoilKind::Clay);
    let [left, right] = [shoring.pressed()[0].x, shoring.pressed()[1].x];
    eprintln!("pressed {left:.0} and {right:.0} N against {rest:.0} at rest");
    assert!((left / rest - 1.0).abs() < 0.02 && (right / rest + 1.0).abs() < 0.02, "{left}, {right} against {rest}");
    let pose = world.pose(*body).unwrap();
    let moved = (pose.position - DVec3::new(0.5, -1.0, 0.0)).length() + pose.rotation.to_scaled_axis().length();
    assert!(moved < 1e-4, "{moved}");
}

/// In sand the plated face does not cave, though the trench's open ends do.
#[test]
fn plated_sand_does_not_cave() {
    let mut site = boxed(SoilKind::Sand, 12);
    run(&mut site, &[], 480);
    for x in [-1, 8] {
        assert_eq!(site.1.world().solid_units(CellPos::new(x, 0)), 0, "the face at {x} caved");
    }
    assert!(site.1.world().solid_units(CellPos::new(4, 13)) < 0, "the open end stood");
}

/// Between a soil's three states: Rankine's active pressure `K_a γ z − 2 c √K_a`, none where cohesion stands the soil up,
/// once the plate has gone a thousandth of the depth from it; Jaky's at rest where it stands; and his passive
/// `K_p γ z + 2 c √K_p` a fiftieth into it. For sand and clay 2 m down, by hand from their own `c`, `φ` and `γ`.
#[test]
fn soil_goes_from_active_to_passive() {
    for kind in [SoilKind::Sand, SoilKind::Clay] {
        let p = kind.params();
        let (c, phi) = (p.cohesion.value(), p.friction.value());
        let over = p.bank_density.value() * GRAVITY * 2.0;
        let tan = (core::f64::consts::FRAC_PI_4 - 0.5 * phi).tan();
        let states = super::Rankine::new(kind, (kind.params().cohesion, kind.params().friction)).states(over);
        let active = (tan * tan * over - 2.0 * c * tan).max(0.0);
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9 * over;
        assert!(near(super::between(states, -0.002), active));
        assert!(near(super::between(states, 0.0), (1.0 - phi.sin()) * over));
        assert!(near(super::between(states, 0.03), over / (tan * tan) + 2.0 * c / tan));
    }
}

/// Dug out behind one plate, the box is pushed that way by the other face's sand. Propped at that face's centre of pressure
/// with a fifth more than the sand's active pressure, and less than it presses with at rest, the box gives a millimetre or
/// less and the soil comes to press with what the prop does.
#[test]
fn face_let_go_presses_with_its_active_pressure() {
    let (rest, active) = hand(SoilKind::Sand);
    let let_go = |prop: f64| {
        let (mut world, mut terrain, mut shoring, body) = boxed(SoilKind::Sand, 12);
        let dug = (-12..12).flat_map(|z| (8..32).map(move |x| CellPos::new(x, z))).zip(0u32..);
        let commits = dug.map(|(cell, sub)| kn_terrain::Commit {
            body: 1,
            sub,
            edit: kn_terrain::Edit::Bank { cell, units: i32::try_from(-2 * PER_METER).unwrap() },
        });
        let _ = terrain.step(commits.collect(), &kn_terrain::Weather::default(), Seconds::new(1.0 / 240.0));
        // The ground held as it is: its open ends are not what is asked about.
        let steps = if prop > 0.0 { 2_400 } else { 8 };
        for _ in 0..steps {
            let at = world.pose(body).unwrap().position - DVec3::Y * (DEPTH / 6.0);
            world.apply_force(body, DVec3::NEG_X * prop, at);
            let _ = shoring.press(&mut world, terrain.world(), &[]);
            world.step();
        }
        let pressed: Vec<f64> = shoring.pressed().iter().map(|f| f.x).collect();
        (pressed, world.pose(body).unwrap().position.x - 0.5)
    };
    let (free, gone) = let_go(0.0);
    let (held, moved) = let_go(1.2 * active);
    eprintln!(
        "at rest {rest:.0}, active {active:.0}; free {free:.0?} after {gone:.4} m, propped {held:.0?} at {moved:.5} m"
    );
    let held: f64 = held.iter().sum();
    assert!(gone > 0.004, "{gone}");
    assert!((held / (1.2 * active) - 1.0).abs() < 0.01 && moved.abs() < 0.004, "{held} against {}", 1.2 * active);
}

/// A 60 kN pad 0.5 m behind a plate presses on it through the soil: over the plate's four metres and two down it adds
/// `K_a` to `1 − sin φ` of what spreads onto it, and on the side it stands.
#[test]
fn load_behind_a_plate_presses_on_it() {
    let mut plain = boxed(SoilKind::Sand, 12);
    run(&mut plain, &[], 60);
    let mut loaded = boxed(SoilKind::Sand, 12);
    let pad = Bearing { cell: CellPos::new(-5, 0), load: Newtons::new(60e3), breadth: Meters::new(0.6) };
    run(&mut loaded, &[pad], 60);
    let more = loaded.2.pressed()[0].x - plain.2.pressed()[0].x;
    eprintln!("the pad adds {more:.0} N");
    assert!(more > 5e3 && more < 40e3, "{more}");
}
