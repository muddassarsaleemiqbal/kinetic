//! A carried load's mass reaches its body exactly, and soil coming and going keeps momentum as a variable-mass body
//! does (Meriam & Kraige, *Engineering Mechanics: Dynamics*, section 4/7).

use kn_math::DVec3;
use kn_physics::{BodyDesc, ExternalKind, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::Meters;

mod bed;

use super::Load;

/// About a tonne of clay: 1.2 m³ of bank would be 2,000 kg (`terrain.md` §4.2), this is half of it.
const TICKS: u64 = 1_600_000_000;

fn world(gravity: f64) -> World {
    World::new(Settings { gravity: DVec3::new(0.0, -gravity, 0.0), ..Settings::default() })
}

fn clay() -> Ledger {
    let mut l = Ledger::new();
    assert!(l.add(SoilKind::Clay, TICKS));
    l
}

fn cube(w: &mut World, velocity: DVec3) -> (kn_physics::BodyId, f64) {
    let shape = Shape::cuboid(DVec3::splat(0.5));
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * 2.0));
    desc.velocity = velocity;
    let body = w.add_body(&desc).unwrap();
    (body, kn_physics::MassProperties::of(&shape, &Material::STEEL).mass.value())
}

/// Soil scooped from the bank at rest slows the body to `M v / (M + m)` when it comes in on the line of the body's
/// motion through its centre of mass; poured out at the body's own speed, it leaves the body's speed as it was.
#[test]
fn soil_scooped_at_rest_slows_the_body_by_its_share_and_pours_out_with_no_kick() {
    let mut w = world(0.0);
    let v = DVec3::Y * 1.5;
    let (body, big) = cube(&mut w, v);
    let mut load = Load::new(body, DVec3::new(0.0, 0.25, 0.0), Meters::new(1.0), Meters::new(1.0)).unwrap();
    let mut soil = clay();
    assert!(load.fill(&mut w, &mut soil));
    assert_eq!(soil, Ledger::new(), "all of it went in");
    let m = load.soil().mass().value();
    assert!((m - 1000.0).abs() < 1e-9);
    w.step();
    let (slowed, spin) = w.velocity(body).unwrap();
    let want = v * (big / (big + m));
    assert!((slowed - want).length() < 1e-9 * v.length(), "{slowed} vs {want}");
    assert!(spin.length() < 1e-12, "the load came in on the line of the motion: no spin, {spin}");

    let half = load.pour(&mut w, TICKS / 2);
    assert_eq!(half.ticks(SoilKind::Clay), TICKS / 2);
    w.step();
    let rest = load.pour(&mut w, TICKS);
    assert_eq!(rest.ticks(SoilKind::Clay), TICKS / 2);
    assert_eq!(*load.soil(), Ledger::new());
    w.step();
    let after = w.velocity(body).unwrap().0;
    assert!((after - want).length() < 1e-9 * v.length(), "pouring kicked it: {after} vs {want}");
    assert_eq!(w.body_payload(body), None);
}

/// Scooped off the line of the motion, the soil sets the body turning, and the body and its load keep the body's
/// momentum `M v` between them: `(M + m) v_o + m ω × r = M v`, with `v_o` the body's own centre's velocity and `r`
/// the load's centre from it.
#[test]
fn soil_scooped_off_the_line_keeps_the_momentum() {
    let mut w = world(0.0);
    let v = DVec3::new(1.5, 0.0, -0.5);
    let (body, big) = cube(&mut w, v);
    let mut load = Load::new(body, DVec3::new(0.2, 0.25, -0.1), Meters::new(1.0), Meters::new(1.2)).unwrap();
    assert!(load.fill(&mut w, &mut clay()));
    let m = load.soil().mass().value();
    w.step();
    let (vo, spin) = w.velocity(body).unwrap();
    assert!(spin.length() > 0.01, "an off-centre load turns it");
    let r = w.pose(body).unwrap().rotation * load.payload().centre;
    let p = vo * (big + m) + spin.cross(r) * m;
    assert!((p - v * big).length() < 1e-9 * big * v.length(), "{p} vs {}", v * big);
}

/// A loaded body resting on a support puts its own weight and the soil's on it: `(M + m) g`.
#[test]
fn a_held_load_weighs_on_its_support() {
    let g = 9.81;
    let mut w = world(g);
    let (body, big) = cube(&mut w, DVec3::ZERO);
    let at = DVec3::Y * 2.0;
    let hold = w
        .add_external_row(
            &[RowSide::Body { body, force: DVec3::Y, point: at, moment: DVec3::ZERO }],
            ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 },
        )
        .unwrap();
    let mut load = Load::new(body, DVec3::new(0.0, 0.25, 0.0), Meters::new(1.0), Meters::new(1.0)).unwrap();
    assert!(load.fill(&mut w, &mut clay()));
    for _ in 0..240 {
        w.step();
    }
    let m = load.soil().mass().value();
    let up = w.external_row_force(hold).unwrap();
    assert!((up - (big + m) * g).abs() < 1e-6 * (big + m) * g, "{up} vs {}", (big + m) * g);
}
