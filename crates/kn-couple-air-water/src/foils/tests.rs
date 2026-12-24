//! Wings in the water, by hand.

use kn_physics::{BodyDesc, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, MetersPerSecondSquared, PascalSeconds};

use super::*;

const FOIL: Foil = Foil { chord: Meters::new(0.3), thick: 0.1, idle: Radians::new(0.0) };

fn sea() -> Water {
    Water {
        density: KilogramsPerCubicMeter::new(1025.0),
        viscosity: PascalSeconds::new(1.188_3e-3),
        gravity: MetersPerSecondSquared::new(9.806_65),
    }
}

/// A body of `mass` at `height` over the still water, moving ahead at `speed`.
fn drawn(mass: f64, height: f64, speed: f64) -> (World, BodyId) {
    let mut w = World::new(Settings { gravity: DVec3::Y * -9.806_65, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::new(4.0, 0.5, 1.0));
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [mass, 2.0 * mass, 2.0 * mass].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc = BodyDesc::dynamic(shape, Material::ALUMINIUM, Pose::at(DVec3::Y * height)).with_mass(props);
    desc.velocity = DVec3::X * speed;
    let id = w.add_body(&desc).unwrap();
    (w, id)
}

/// A level wing of 3 m by 0.3 m, half a metre down at 8 m/s and 3 degrees, lifts `½ ρ V² S a α`, `a` its section's `2π · 0.9796` near the
/// surface less a downwash of `1 + 1/3` of its aspect's: 4.807 a radian or so, 7.54 kN. Driven under it at 15 degrees with its tips out, air goes
/// down to its middle.
#[test]
fn a_level_wing_lifts_by_hand_and_air_gets_down_one_driven_hard() {
    let still = |_: DVec3| Meters::new(0.0);
    let calm = |_: DVec3| DVec3::ZERO;
    let (mut w, id) = drawn(1_000.0, 0.0, 8.0);
    let arm =
        |tip: DVec3, incidence: f64| Hydrofoil::vee(DVec3::new(0.0, -0.5, 0.0), tip, FOIL, Radians::new(incidence), 6);
    let flown = arm(DVec3::new(0.0, -0.5, 1.5), 3.0_f64.to_radians()).load(&mut w, id, &sea(), &still, &calm);
    let deep: f64 = 0.5 / 0.3;
    let section = core::f64::consts::TAU * (1.0 + 16.0 * deep * deep) / (2.0 + 16.0 * deep * deep);
    let slope = section / (1.0 + section * (1.0 + 1.0 / 3.0) / (10.0 * core::f64::consts::PI));
    let by_hand = 0.5 * 1025.0 * 64.0 * 0.9 * slope * 3.0_f64.to_radians();
    println!("{flown:?} against {by_hand}");
    assert!((flown.lift.value() / by_hand - 1.0).abs() < 1.0e-3 && flown.aired == 0.0, "{flown:?} against {by_hand}");

    let tips = DVec3::new(0.0, 0.3, 1.1);
    let mut wing = arm(tips, 4.0_f64.to_radians());
    assert!(wing.load(&mut w, id, &sea(), &still, &calm).aired == 0.0);
    let mut wing = arm(tips, 15.0_f64.to_radians());
    let driven = wing.load(&mut w, id, &sea(), &still, &calm);
    assert!(driven.aired > 0.99, "{driven:?}");
}

/// A tonne on two V wings that stand out of the water finds its own height: at 10 m/s its lift is its weight, and at 14 m/s it rides higher on
/// about half as much of them.
#[test]
fn a_boat_on_vees_finds_its_own_height() {
    let still = |_: DVec3| Meters::new(0.0);
    let calm = |_: DVec3| DVec3::ZERO;
    let ride = |speed: f64| {
        let (mut w, id) = drawn(1_000.0, 0.7, speed);
        let mut wings = [1.5, -1.5]
            .map(|x| Hydrofoil::vee(DVec3::new(x, -1.0, 0.0), DVec3::new(x, 0.0, 1.4), FOIL, Radians::new(0.06), 8));
        let mut out = (0.0, 0.0, 0.0);
        for step in 0..240 * 15 {
            let (pose, (v, _)) = (w.pose(id).unwrap(), w.velocity(id).unwrap());
            w.apply_force(id, DVec3::X * ((speed - v.x) * 5_000.0), pose.position);
            let flown = wings.iter_mut().map(|f| f.load(&mut w, id, &sea(), &still, &calm)).collect::<Vec<_>>();
            w.step();
            if step >= 240 * 14 {
                out.0 += pose.position.y / 240.0;
                out.1 += flown.iter().map(|f| f.lift.value()).sum::<f64>() / 240.0;
                out.2 += flown.iter().map(|f| f.wetted).sum::<f64>() / 240.0;
            }
        }
        out
    };
    let [slow, fast] = [10.0, 14.0].map(ride);
    println!("{slow:?} {fast:?}");
    assert!([slow, fast].iter().all(|r| (r.1 / 9_806.65 - 1.0).abs() < 0.01), "{slow:?} {fast:?}");
    assert!(fast.0 > slow.0 + 0.1 && (0.35..0.7).contains(&(fast.2 / slow.2)), "{slow:?} {fast:?}");
}
