use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Settings, Shape};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{MacroMap, Strata};
use kn_units::{Kilograms, Seconds};

use super::*;

/// How fast they are drawn, m/s.
const FAST: f64 = 2.0;

/// What a run ends with: how deep they stand, m; what they draw back with, bear up with and push to the side with, N; how fast they turn, rad/s; and the ground.
struct Run {
    depth: f64,
    draft: f64,
    up: f64,
    side: f64,
    turns: f64,
    found: DiscForce,
    terrain: Terrain,
    held: u64,
}

/// `count` of `disc`, 0.23 m apart, turned by `turned`, under a frame with `load` N on it for each, drawn 4 m through `kind`, held straight and free to sink, on their bearing or `seized`.
fn drawn(kind: SoilKind, (disc, count): (Disc, u32), load: f64, seized: bool) -> Run {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 50_000)])));
    let mut w = World::new(Settings::default());
    let g = w.settings().gravity.length();
    let r = disc.radius.value();
    let start = DVec3::new(0.0, r + 0.5, 4.06);
    let shaft_mass = 20.0;
    let heavy = Kilograms::new(f64::from(count) * load / g - shaft_mass);
    let shape = Shape::cuboid(DVec3::new(0.5, 0.2, 0.5));
    let mut frame = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start));
    frame.velocity = DVec3::X * FAST;
    let frame = frame.with_mass(kn_physics::MassProperties {
        mass: heavy,
        inertia: [kn_units::KilogramMetersSquared::new(20.0); 3],
        volume: shape.volume(),
    });
    let frame = w.add_body(&frame).unwrap();
    let below = DVec3::NEG_Y * 0.5;
    let mut shaft = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.15)), Material::STEEL, Pose::at(start + below));
    shaft.velocity = DVec3::X * FAST;
    let shaft = shaft.with_mass(kn_physics::MassProperties {
        mass: Kilograms::new(shaft_mass),
        inertia: [kn_units::KilogramMetersSquared::new(0.5); 3],
        volume: Shape::cuboid(DVec3::splat(0.15)).volume(),
    });
    let shaft = w.add_body(&shaft).unwrap();
    w.ignore_contacts(frame, shaft);
    let turned = disc.angle.value();
    let axle = DVec3::new(libm::sin(turned), 0.0, libm::cos(turned));
    let hub = JointDesc::new(JointKind::Hinge { limits: None }, below, DVec3::ZERO, axle);
    let hub = w.add_joint(frame, shaft, &hub).unwrap();
    let brake = ExternalKind::Bounded { cap: if seized { 1e6 } else { 0.0 }, slope: 0.0, rate: 0.0 };
    w.add_external_row(&[RowSide::Joint { joint: hub, j: DVec3::X }], brake).unwrap();
    let hold = |w: &mut World, force, moment, rate| {
        let side = [RowSide::Body { body: frame, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap()
    };
    let _ = hold(&mut w, DVec3::X, DVec3::ZERO, FAST);
    let guide = hold(&mut w, DVec3::Z, DVec3::ZERO, 0.0);
    for m in [DVec3::X, DVec3::Y, DVec3::Z] {
        let _ = hold(&mut w, DVec3::ZERO, m, 0.0);
    }
    let mut discs = Discs::new(&mut w, (frame, shaft, 5), (below, axle), disc, (count, Meters::new(0.23))).unwrap();
    for _ in 0..480 {
        assert!(discs.prepare(&mut w, terrain.world()));
        w.step();
        let commits = discs.commits(&w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(1.0 / 240.0));
        for (id, mut soil) in terrain.take_cut() {
            assert!(discs.fill(id, &mut soil));
        }
    }
    let [draft, up] = discs.draft(&w, DVec3::X).map(Newtons::value);
    let spin = w.velocity(shaft).unwrap().1;
    Run {
        depth: discs.depth().value(),
        draft,
        up,
        side: w.external_row_force(guide).unwrap(),
        turns: spin.dot(axle),
        found: *discs.found(),
        held: discs.held().total(),
        terrain,
    }
}

/// A coulter goes in until the clay bears its weight, turns at `v / R` as it rolls, and draws back with the edge's and the rub's force alone. With its bearing seized it does not turn, and the
/// soil's whole grip on it is on top.
#[test]
fn a_coulter_rolls_as_deep_as_its_weight_takes_it() {
    let load = 885.0;
    let rolls = drawn(SoilKind::Clay, (Disc::COULTER, 1), load, false);
    let stuck = drawn(SoilKind::Clay, (Disc::COULTER, 1), load, true);
    for r in [&rolls, &stuck] {
        println!(
            "{:.4} m deep, draft {:.0} N, up {:.0}, side {:.1}, turns {:.2} rad/s",
            r.depth, r.draft, r.up, r.side, r.turns
        );
        assert!((r.depth - 0.1).abs() < 0.002 && (r.up / load - 1.0).abs() < 0.01 && r.side.abs() < 1.0);
    }
    assert!((rolls.turns.abs() / (FAST / 0.25) - 1.0).abs() < 1e-3 && stuck.turns.abs() < 1e-6);
    let straight = Radians::new(0.0);
    assert!((rolls.draft / rolls.found.draft(straight, true).value() - 1.0).abs() < 0.01);
    assert!((stuck.draft / stuck.found.draft(straight, false).value() - 1.0).abs() < 0.01);
}

/// Eight blades of a harrow turned 18° go into loam as deep as their weight takes them, turn at `v cos β / R`, pull and push to the side as the law has one blade, eight times, and
/// leave the ground they went over loose. Not a tick of it is lost.
#[test]
fn a_gang_of_blades_turns_the_ground_over_and_pushes_aside() {
    let r = drawn(SoilKind::Loam, (Disc::HARROW, 8), 320.0, false);
    println!(
        "{:.4} m deep, draft {:.0} N, up {:.0}, side {:.0}, turns {:.2} rad/s",
        r.depth, r.draft, r.up, r.side, r.turns
    );
    let turned = Disc::HARROW.angle;
    let (sin, cos) = (libm::sin(turned.value()), libm::cos(turned.value()));
    assert!((r.up / (8.0 * 320.0) - 1.0).abs() < 0.03, "{} N", r.up);
    assert!((r.turns.abs() / (FAST * cos / 0.28) - 1.0).abs() < 0.01);
    assert!((r.draft / (8.0 * r.found.draft(turned, true).value()) - 1.0).abs() < 0.02);
    let side = 8.0 * (r.found.square.value() * cos - r.found.along.value() * sin);
    assert!((r.side.abs() / side - 1.0).abs() < 0.03, "{} N for {side}", r.side);
    let ground = r.terrain.world();
    let dug = ground.dug().unwrap().total();
    assert!(dug > 0 && ground.total().total() + r.held == dug);
}
