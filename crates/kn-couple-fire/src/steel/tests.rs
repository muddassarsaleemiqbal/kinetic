//! IMP-07 in the world: a loaded steel cantilever welded over a diesel pool fire.

use kn_fire::{Exposure, yield_reduction};
use kn_math::DVec3;
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};
use kn_units::{Kelvin, Meters, Seconds, Watts};

use super::SteelJoint;
use crate::plume::Plume;

/// The steel temperature, °C, at which `k_y,θ` falls to `share`, by EN 1993-1-2 Table 3.1 read linearly.
fn softened_at(share: f64) -> f64 {
    let rows = [(400.0, 1.0), (500.0, 0.78), (600.0, 0.47), (700.0, 0.23), (800.0, 0.11), (900.0, 0.06)];
    for pair in rows.windows(2) {
        let [(t0, k0), (t1, k1)] = [pair[0], pair[1]];
        if share <= k0 && share >= k1 {
            return t0 + (k0 - share) / (k0 - k1) * (t1 - t0);
        }
    }
    f64::NAN
}

/// IMP-07: a 2 m × 100 mm square steel beam welded at one end to a wall by a 35 mm square weld, under gravity, its
/// weld 2 m over a 0.5 m² diesel pool burning at 623 kW (inside its 2.27 m flame). Its weld carries `u` of its cold
/// strength. The steel (A_m/V 200 1/m) heats in the flame's gas a second at a time; past 550 °C it keeps at most
/// 0.625 of its yield; and the world breaks the weld the second its steel passes the temperature where k_y falls to
/// `u`, by hand from Table 3.1, and not a second before.
#[test]
fn imp_07_a_welded_beam_over_a_pool_fire_breaks_when_its_steel_softens_to_its_load() {
    let mut world = World::new(Settings::default());
    let wall = world.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::splat(0.2)),
        Material::STEEL,
        Pose::at(DVec3::new(-0.1, 2.0, 0.0)),
    ));
    let beam = world.add_body(&BodyDesc::dynamic(
        Shape::cuboid(DVec3::new(2.0, 0.1, 0.1)),
        Material::STEEL,
        Pose::at(DVec3::new(1.0, 2.0, 0.0)),
    ));
    let (Ok(wall), Ok(beam)) = (wall, beam) else { unreachable!("the bodies") };
    let weld = Member {
        section: Section::Rectangle { y: Meters::new(0.035), z: Meters::new(0.035) },
        material: Material::STEEL,
    };
    let desc = JointDesc::new(JointKind::Fixed, DVec3::X * 0.1, DVec3::X * -1.0, DVec3::X).with_member(weld);
    let joint = world.add_joint(wall, beam, &desc).unwrap_or_else(|_| unreachable!("the weld"));
    world.step();
    let u = world.joint_stress(joint).map_or(f64::NAN, |s| s.utilisation);
    assert!((0.2..0.6).contains(&u), "the weld's cold utilisation {u}");
    let hand = softened_at(u);
    let steel = kn_fire::Member { section_factor: 200.0, shadow: 1.0, temperature: Kelvin::STANDARD_AMBIENT };
    let mut heated = SteelJoint { joint, cold: weld, steel };
    let plume = Plume { heat: Watts::new(623.25e3), diameter: 0.7979 };
    let gas = Exposure::Gas(plume.gas(2.0));
    let mut was = 20.0;
    for second in 0..3600_u32 {
        heated.heat(&mut world, gas, Seconds::new(f64::from(second)), Seconds::new(1.0));
        world.step();
        let now = heated.steel.temperature.to_celsius();
        if now > 550.0 {
            assert!(yield_reduction(heated.steel.temperature) <= 0.625 + 1e-12);
        }
        if world.is_broken(joint) {
            assert!(was < hand && now >= hand, "broke between {was} and {now} °C, by hand at {hand} °C");
            return;
        }
        assert!(now < hand, "whole at {now} °C, past the hand {hand} °C");
        was = now;
    }
    unreachable!("the weld never broke");
}
