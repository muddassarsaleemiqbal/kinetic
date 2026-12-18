//! A body in the air: its terminal speed, and a light plate a stiff wind would throw past its speed if the damping
//! were explicit.

use kn_aero_surface::Shape as Skin;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds};

use crate::{AeroBody, Medium};

/// Still sea-level air, or wind `wind` (ISO 2533: 1.225 kg/m³, 1.789e-5 Pa·s, 340.3 m/s).
fn air(wind: DVec3) -> Medium {
    Medium {
        wind,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.789e-5),
        sound: MetersPerSecond::new(340.3),
    }
}

/// A world with `gravity` holding one box of `size` and `density`, the same box as its skin: the world and the body.
fn boxed(gravity: DVec3, size: DVec3, density: f64) -> (World, AeroBody) {
    let mut world = World::new(Settings { gravity, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(density), ..Material::WOOD };
    let desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::new(DVec3::Y * 1_000.0, DQuat::IDENTITY));
    let body = world.add_body(&desc).unwrap();
    (world, AeroBody::new(body, Skin::cuboid(size, Meters::new(0.0)), Vec::new()))
}

/// A sharp 1 m cube of 30 kg dropped from rest falls ever faster toward its terminal speed and never past it, and
/// holds it: by hand `m g = ½ ρ V² C_D(V)` with the panels' `C_D = 0.80 + 0.25 + 4 C_f(Re)` = 1.0620, so 21.2704 m/s,
/// reached to 0.1 % in 15 s.
#[test]
fn a_falling_cube_reaches_its_terminal_speed() {
    let (mut world, mut cube) = boxed(DVec3::new(0.0, -9.81, 0.0), DVec3::ONE, 30.0);
    let medium = air(DVec3::ZERO);
    let mut last = 0.0;
    for _ in 0..(240 * 15) {
        assert!(cube.load(&mut world, &medium));
        world.step();
        let fall = -world.velocity(cube.body).unwrap().0.y;
        assert!(fall >= last - 1e-9 && fall <= 21.2705, "{fall} after {last}");
        last = fall;
    }
    assert!((last / 21.2704 - 1.0).abs() < 1e-3, "terminal {last}");
}

/// A 20 g plate, 1 m × 0.5 m broadside to a 20 m/s wind: its drag's slope `c = dF/dV` = 14.30 N·s/m gives
/// `c h / m` = 2.98, past explicit Euler's 2, which would throw it to 29.8 m/s in one step. Taken implicitly its first
/// step is `h F / (m + h c)` = 7.488 m/s by hand (`F` = 143.03 N), and it then gains on the wind every step without
/// ever passing it, within 1 % of it in 2 s.
#[test]
fn a_light_plate_in_a_stiff_wind_never_passes_the_wind() {
    let (mut world, mut plate) = boxed(DVec3::ZERO, DVec3::new(0.02, 1.0, 0.5), 2.0);
    let medium = air(DVec3::X * 20.0);
    let mut last = 0.0;
    for step in 0..480 {
        assert!(plate.load(&mut world, &medium));
        world.step();
        let v = world.velocity(plate.body).unwrap().0.x;
        if step == 0 {
            assert!((v / 7.4884 - 1.0).abs() < 1e-3, "first step {v}");
        }
        assert!(v > last && v < 20.0, "step {step}: {v} after {last}");
        last = v;
    }
    assert!(last > 19.8, "{last}");
}
