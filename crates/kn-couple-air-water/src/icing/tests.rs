//! Ice on a flying body against AERO-10's hand calculation.

use kn_aero_surface::{Section, Shape, Wing};
use kn_atmo::AtmoSample;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape as Collider, World};
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Pascals, RadiansPerSecond, Seconds,
};

use super::icing;
use crate::{AeroBody, Medium, Mounted};

/// A 10 m wing of 1 m chord, 12 % thick, held ten minutes at 50 m/s in AERO-10's cloud: 13.384 mm of glaze over 0.12 m
/// of front along 10 m weighs 14.73 kg, sits at the wing 2 m ahead of the body's centre, and pulls the body down there:
/// over a step in air that stands still beside it the body gains `m_ice g h` of momentum beyond its own weight's.
#[test]
fn ten_minutes_of_glaze_weighs_on_the_wing() {
    let mut w = World::new(Settings::default());
    let hull = Collider::cuboid(DVec3::new(4.0, 1.0, 1.0));
    let mut desc = BodyDesc::dynamic(hull, Material::ALUMINIUM, Pose::at(DVec3::Y * 1000.0));
    desc.velocity = DVec3::X * 50.0;
    let body = w.add_body(&desc).unwrap();
    let mass = hull.volume().value() * Material::ALUMINIUM.density.value();
    let wing = Wing::rectangular(Meters::new(10.0), Meters::new(1.0), 8, Section::thin(0.006));
    let mounted = Mounted { wing, origin: DVec3::X * 2.0, turn: DQuat::from_rotation_x(core::f64::consts::FRAC_PI_2) };
    let mut aero = AeroBody::new(body, Shape::default(), vec![mounted]);
    let sample = AtmoSample {
        temperature: Kelvin::new(268.15).unwrap(),
        pressure: Pascals::new(101_325.0),
        density: KilogramsPerCubicMeter::new(1.316),
        speed_of_sound: MetersPerSecond::new(328.3),
        dynamic_viscosity: PascalSeconds::new(1.6911e-5),
        relative_humidity: 1.0,
        dew_point: Kelvin::new(268.15).unwrap(),
        water: KilogramsPerCubicMeter::new(0.5e-3),
        droplet: Meters::new(20e-6),
        wind_vel: DVec3::ZERO,
        wind_ang_rate: [RadiansPerSecond::ZERO; 3],
    };
    let medium = |wind: DVec3| Medium {
        wind,
        density: sample.density,
        viscosity: sample.dynamic_viscosity,
        sound: sample.speed_of_sound,
    };
    for _ in 0..600 {
        assert!(aero.ice(&w, &medium(DVec3::ZERO), &icing(&sample), MetersPerSecond::ZERO, Seconds::new(1.0)));
    }
    let (ice, at) = aero.iced();
    assert!((ice.value() - 14.73).abs() < 0.03, "{ice}");
    assert!((at - DVec3::X * 2.0).length() < 1e-9, "at {at}");
    assert!(aero.load(&mut w, &medium(DVec3::X * 50.0)));
    w.step();
    let (gravity, step) = (w.settings().gravity.y, w.settings().step.value());
    let (v, spin) = w.velocity(body).unwrap();
    let wanted = (mass + ice.value()) * gravity * step;
    assert!((v.y * mass / wanted - 1.0).abs() < 1e-6, "{} N s, {wanted}", v.y * mass);
    assert!(spin.z < 0.0, "turned by {spin}");
}
