//! Rigid bodies on the ground's columns, against hand calculations: a body's weight carried, Coulomb's friction held
//! and slid at, a thin plate stopped, a body held up by a raised block, and a ball rolling across flush cells with no
//! bump.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, Strata, World as Ground};
use kn_units::Meters;

use super::Rest;

const MU: f64 = 0.6;

fn ground() -> Ground {
    Ground::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 250_000)])))
}

fn body(w: &mut World, shape: Shape, pose: Pose, velocity: DVec3) -> (BodyId, f64) {
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose);
    desc.velocity = velocity;
    let id = w.add_body(&desc).unwrap();
    (id, kn_physics::MassProperties::of(&shape, &Material::STEEL).mass.value())
}

fn run(w: &mut World, g: &Ground, rest: &mut Rest, steps: u32, mut each: impl FnMut(&mut World, u32)) {
    for k in 0..steps {
        assert!(rest.prepare(w, g));
        each(w, k);
        w.step();
    }
}

/// A box dropped on flat ground comes to rest on its surface, its weight `m g` on the ground.
#[test]
fn a_dropped_box_rests_on_the_surface_and_the_ground_carries_its_weight() {
    let mut w = World::new(Settings::default());
    let g = -w.settings().gravity.y;
    let shape = Shape::cuboid(DVec3::new(1.0, 0.5, 1.0));
    let (b, m) = body(&mut w, shape, Pose::at(DVec3::new(0.3, 0.75, -0.2)), DVec3::ZERO);
    let mut rest = Rest::new(b, shape, MU).unwrap();
    run(&mut w, &ground(), &mut rest, 480, |_, _| {});
    let p = w.pose(b).unwrap().position;
    assert!((p.y - 0.25).abs() < 1e-3, "it rests at {} with its bottom at {}", p.y, p.y - 0.25);
    assert!(w.velocity(b).unwrap().0.length() < 1e-6);
    let up = rest.support(&w);
    assert!((up.y - m * g).abs() < 1e-6 * m * g, "the ground carries {} of {}", up.y, m * g);
    assert!(rest.touches() <= 4, "{} touches", rest.touches());
}

/// Pushed sideways below `μ m g` a resting box stays put; above it, it slides at `a = (F − μ m g) / m`.
#[test]
fn friction_holds_below_coulombs_limit_and_slides_at_it() {
    for (share, moves) in [(0.5, false), (1.5, true)] {
        let mut w = World::new(Settings::default());
        let g = -w.settings().gravity.y;
        let shape = Shape::cuboid(DVec3::new(1.0, 0.5, 1.0));
        let (b, m) = body(&mut w, shape, Pose::at(DVec3::new(0.0, 0.25, 0.0)), DVec3::ZERO);
        let mut rest = Rest::new(b, shape, MU).unwrap();
        let ground = ground();
        run(&mut w, &ground, &mut rest, 120, |_, _| {});
        let push = DVec3::new(0.6, 0.0, 0.8) * (share * MU * m * g);
        let start = w.velocity(b).unwrap().0;
        let steps = 240;
        run(&mut w, &ground, &mut rest, steps, |w, _| {
            let at = w.pose(b).unwrap().position;
            w.apply_force(b, push, at);
        });
        let v = w.velocity(b).unwrap().0;
        if moves {
            let want = (push.length() - MU * m * g) / m;
            let a = (v - start).length();
            assert!((a - want).abs() < 0.01 * want, "slid at {a} m/s² against {want}");
            assert!(v.normalize().dot(push.normalize()) > 0.9999, "slid along the push: {v}");
        } else {
            assert!(v.length() < 1e-6, "moved at {v} under {share} of its limit");
        }
    }
}

/// A plate 10 mm thick, falling edge first at 20 m/s (83 mm a step), stops on the surface: the ground is solid below
/// its surface, not a sheet.
#[test]
fn a_thin_plate_falling_edge_first_stops_on_the_surface() {
    let mut w = World::new(Settings::default());
    let shape = Shape::cuboid(DVec3::new(1.0, 0.01, 0.6));
    let pose = Pose { position: DVec3::new(0.0, 0.6, 0.0), rotation: DQuat::from_rotation_z(1.2) };
    let (b, _) = body(&mut w, shape, pose, DVec3::new(0.0, -20.0, 0.0));
    let mut rest = Rest::new(b, shape, MU).unwrap();
    let ground = ground();
    run(&mut w, &ground, &mut rest, 240, |w, k| {
        let p = w.pose(b).unwrap();
        let low = lowest(&p, DVec3::new(0.5, 0.005, 0.3));
        assert!(low > -0.01, "step {k}: its lowest point is {low} m into the ground");
    });
}

/// A box set on a raised block 0.375 m square and 0.2 m high, narrower than itself, rests on the block's top: the
/// block's corners hold its face up.
#[test]
fn a_raised_block_holds_up_a_box_wider_than_itself() {
    let mut ground = ground();
    for x in -1..=1 {
        for z in -1..=1 {
            ground.set_bank(CellPos::new(x, z), 5_000);
        }
    }
    let mut w = World::new(Settings::default());
    let shape = Shape::cuboid(DVec3::new(1.0, 0.2, 1.0));
    let (b, _) = body(&mut w, shape, Pose::at(DVec3::new(0.0625, 0.32, 0.0625)), DVec3::ZERO);
    let mut rest = Rest::new(b, shape, MU).unwrap();
    run(&mut w, &ground, &mut rest, 480, |_, _| {});
    let p = w.pose(b).unwrap();
    assert!((p.position.y - 0.3).abs() < 1e-3, "it rests at {}", p.position.y);
    assert!(p.rotation.angle_between(DQuat::IDENTITY) < 1e-3, "it tipped");
}

/// A ball rolling across flush cells never leaves the ground or bumps: no ghost edges between cells.
#[test]
fn a_ball_rolls_across_flush_cells_without_a_bump() {
    let mut w = World::new(Settings::default());
    let r = 0.3;
    let shape = Shape::Sphere { radius: Meters::new(r) };
    let (b, _) = body(&mut w, shape, Pose::at(DVec3::new(0.0, r, 0.0)), DVec3::new(2.0, 0.0, 0.7));
    let mut rest = Rest::new(b, shape, MU).unwrap();
    let ground = ground();
    run(&mut w, &ground, &mut rest, 480, |w, k| {
        let y = w.pose(b).unwrap().position.y;
        assert!((y - r).abs() < 1e-3, "step {k}: its centre is at {y}");
        let vy = w.velocity(b).unwrap().0.y;
        assert!(vy.abs() < 0.01, "step {k}: bumped at {vy} m/s");
    });
    let (v, spin) = w.velocity(b).unwrap();
    // Rolling: the contact point is still, `v = ω × r` with `r` from the contact up to the centre.
    let slip = v + spin.cross(DVec3::Y * -r);
    assert!(slip.length() < 1e-3 * v.length(), "it slips at {slip}");
}

/// The lowest point of a box of half extents `h` at pose `p`.
fn lowest(p: &Pose, h: DVec3) -> f64 {
    let mut low = f64::INFINITY;
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                low = low.min(p.transform_point(DVec3::new(sx * h.x, sy * h.y, sz * h.z)).y);
            }
        }
    }
    low
}
