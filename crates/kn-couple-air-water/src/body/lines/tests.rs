//! Wings solved as one against the same wings solved in turn.

use kn_aero_surface::{Flap, Section, Shape as Skin, Strip, Wing};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Radians};

use super::super::{AeroBody, Medium, Mounted, Moving};

/// A rectangular wing in `count` strips whose outer flap is set by `flap` rad.
fn wing((span, chord, count): (f64, f64, u32), flap: f64) -> Wing {
    let section = Section { lift_max: 1.5, lift_min: -1.2, drag_lift: 0.01, reynolds: 6e6, ..Section::thin(0.008) };
    let plain = Wing::rectangular(Meters::new(span), Meters::new(chord), count, section);
    let set = |s: &Strip| Strip { flap: Some(Flap { deflection: Radians::new(flap), ..Flap::new(0.25) }), ..*s };
    let mut wing =
        Wing::new(plain.strips().iter().enumerate().map(|(i, s)| if i < 3 { set(s) } else { *s }).collect(), DVec3::X);
    wing.set_ground((flap > 0.05).then(|| Meters::new(2.0)));
    wing
}

/// An aeroplane's wing, tailplane and fin, its x axis ahead, its y up.
fn aeroplane() -> Vec<Mounted> {
    let level = DQuat::from_rotation_y(core::f64::consts::PI) * DQuat::from_rotation_x(-core::f64::consts::FRAC_PI_2);
    let up = DQuat::from_rotation_y(core::f64::consts::PI);
    vec![
        Mounted { wing: wing((11.0, 1.5, 12), 0.08), origin: DVec3::new(-0.25, -0.4, 0.0), turn: level },
        Mounted { wing: wing((3.6, 0.9, 6), -0.03), origin: DVec3::new(-4.6, 0.2, 0.0), turn: level },
        Mounted { wing: wing((1.5, 1.1, 4), 0.02), origin: DVec3::new(-4.6, 1.45, 0.0), turn: up },
    ]
}

/// In a cruise, a climb, a slip, a roll and a gust, the wings solved as one feel what they do solved in turn, to a part in 10⁹, and their Jacobian
/// (the skin's worked out by hand) is the central differences' of the whole model to a part in 10⁵ of its largest entry in the same row's units; past the stall
/// their circulations are the same to the bit, as they are then solved in turn.
#[test]
fn as_one_they_feel_what_they_do_in_turn() {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::default());
    let skin = Skin::cuboid(DVec3::new(8.0, 1.4, 1.2), Meters::new(0.1));
    let body = AeroBody::new(world.add_body(&desc).unwrap(), skin, aeroplane());
    let medium = Medium {
        wind: DVec3::ZERO,
        density: KilogramsPerCubicMeter::new(1.1),
        viscosity: PascalSeconds::new(1.789e-5),
        sound: MetersPerSecond::new(335.0),
    };
    let extra = vec![vec![DVec3::new(0.0, 0.4, 0.1); 12], vec![DVec3::ZERO; 6], vec![DVec3::ZERO; 4]];
    let moving = Moving { medium: &medium, jets: &[], extra: &extra, skin: &[] };
    let cases = [
        (DVec3::new(-55.0, 6.0, 1.0), DVec3::ZERO, false),
        (DVec3::new(-35.0, 5.5, 0.5), DVec3::new(0.0, 0.0, 0.05), false),
        (DVec3::new(-50.0, 1.0, 9.0), DVec3::new(0.1, -0.2, 0.0), false),
        (DVec3::new(-60.0, 3.0, -6.0), DVec3::new(0.7, 0.1, 0.1), false),
        (DVec3::new(-12.0, 14.0, 1.0), DVec3::ZERO, true),
    ];
    for (still, spin, stalled) in cases {
        let (mut one, mut turn) = (body.wings.clone(), body.wings.clone());
        let (a, ca) = body.answers(&mut one, &moving, (still, spin), true);
        let (b, cb) = body.answers(&mut turn, &moving, (still, spin), false);
        if stalled {
            for (m, n) in one.iter().zip(&turn) {
                assert_eq!(m.wing.circulation(), n.wing.circulation());
            }
            continue;
        }
        let off = (a.force - b.force).length() + (a.moment - b.moment).length();
        assert!(off < 1e-9 * (b.force.length() + b.moment.length()), "{still}: {off}, {a:?} against {b:?}");
        for (m, n) in one.iter().zip(&turn) {
            for (g, h) in m.wing.circulation().iter().zip(n.wing.circulation()) {
                assert!((g - h).abs() < 1e-8 * h.abs().max(1.0), "{g} against {h}");
            }
        }
        for i in 0..6 {
            let largest = (0..6).map(|j| cb.at(i, j).abs()).fold(1.0, f64::max);
            for j in 0..6 {
                let off = (ca.at(i, j) - cb.at(i, j)).abs() / largest;
                assert!(off < 1e-5, "{still}: ({i}, {j}) {} against {}", ca.at(i, j), cb.at(i, j));
            }
        }
    }
}
