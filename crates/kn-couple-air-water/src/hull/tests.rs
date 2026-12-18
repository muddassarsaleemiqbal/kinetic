//! A hull in the water: §9.1's HYDW-03.

use kn_hydro::HydroMesh;
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{AddedInertia, BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters};

use super::HullBody;

/// Standard gravity, m/s².
const G: f64 = 9.80665;
/// Sea water, kg/m³.
const SEA: f64 = 1025.0;

/// Lets the 10 t box, 5 m long, 2 m wide and 2 m tall, go 0.5 m above where it floats in calm sea with the hull
/// `make` gives its body, for 32 s, and gives its heave period over the swings, their count and the widest swing.
fn bob(make: impl FnOnce(BodyId, CubicMeters) -> HullBody) -> (f64, u32, f64) {
    let size = DVec3::new(5.0, 2.0, 2.0);
    let draft = 10_000.0 / (SEA * 10.0);
    let rest = 1.0 - draft;
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(10_000.0 / 20.0), ..Material::WOOD };
    let desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::new(DVec3::Y * (rest + 0.5), DQuat::IDENTITY));
    let body = world.add_body(&desc).unwrap();
    let mut hull = make(body, CubicMeters::new(10_000.0 / SEA));
    let dt = world.settings().step.value();
    let (mut t, mut last, mut crossings, mut widest) = (0.0, 0.5, Vec::new(), 0.0_f64);
    while t < 32.0 {
        assert!(hull.load(&mut world, KilogramsPerCubicMeter::new(SEA), &|_| Meters::new(0.0)));
        world.step();
        t += dt;
        let off = world.pose(body).unwrap().position.y - rest;
        if last < 0.0 && off >= 0.0 {
            crossings.push(t - dt * off / (off - last));
        }
        widest = widest.max(off.abs());
        last = off;
    }
    let (Some(first), Some(end)) = (crossings.first(), crossings.last()) else { panic!("no swing") };
    let swings = u32::try_from(crossings.len().saturating_sub(1)).unwrap();
    ((end - first) / f64::from(swings), swings, widest)
}

/// HYDW-03: the box carrying 12 t of water in heave (more than itself), let go 0.5 m above where it floats. It bobs
/// at `2π √((m + m_A)/(ρ g A_wp))` = 2.9395 s by hand (Newman 1977 ch. 6; Fossen 2011 §5.1), within 3 % over ten
/// swings, and never swings wider than it started (no damping yet: the radiation memory comes with the waves).
#[test]
fn hydw_03_a_box_heavier_with_its_water_bobs_at_its_heave_period() {
    let added = AddedInertia { mass: DMat3::from_diagonal(DVec3::new(0.0, 12_000.0, 0.0)), ..AddedInertia::NONE };
    let (period, swings, widest) =
        bob(|body, floating| HullBody::new(body, HydroMesh::cuboid(DVec3::new(5.0, 2.0, 2.0)), added, floating));
    let by_hand = 2.0 * core::f64::consts::PI * (22_000.0 / (SEA * G * 10.0)).sqrt();
    assert!((by_hand - 2.9395).abs() < 1e-3, "by hand {by_hand}");
    assert!(swings >= 10 && (period / by_hand - 1.0).abs() < 0.03, "{swings} swings at {period} s");
    assert!(widest <= 0.5 + 1e-3, "swung to {widest}");
}

/// The same box with its added mass from its own sections: at its 0.9756 m draft (`H` = 1.025, `σ` = 1) Lewis's
/// form gives `C_v` = 1.42653 and 11 484.07 kg over its 5 m, 4.3 % under the case's 12 t, and it bobs at the
/// 2.9048 s that mass gives by hand, within 3 %, still never wider than it started.
#[test]
fn hydw_03_with_its_added_mass_from_its_own_sections() {
    let shell = HydroMesh::cuboid(DVec3::new(5.0, 2.0, 2.0));
    let floating = CubicMeters::new(10_000.0 / SEA);
    let level = kn_hydro::waterline(&shell, floating);
    assert!((level.value() - (10_000.0 / (SEA * 10.0) - 1.0)).abs() < 1e-12, "{}", level.value());
    let heave = kn_hydro::added_mass(&shell, level, 10, KilogramsPerCubicMeter::new(SEA)).mass.y_axis.y;
    assert!((heave - 11_484.071).abs() < 1e-3, "{heave}");
    assert!((heave / 12_000.0 - 1.0).abs() < 0.05);
    let mut carried = 0.0;
    let (period, swings, widest) = bob(|body, floating| {
        let hull = HullBody::estimated(body, shell, floating, KilogramsPerCubicMeter::new(SEA));
        carried = hull.added.mass.y_axis.y;
        hull
    });
    assert!((carried - heave).abs() < f64::EPSILON * heave, "{carried}");
    let by_hand = 2.0 * core::f64::consts::PI * ((10_000.0 + heave) / (SEA * G * 10.0)).sqrt();
    assert!((by_hand - 2.9048).abs() < 1e-3, "by hand {by_hand}");
    assert!(swings >= 10 && (period / by_hand - 1.0).abs() < 0.03, "{swings} swings at {period} s");
    assert!(widest <= 0.5 + 1e-3, "swung to {widest}");
}
