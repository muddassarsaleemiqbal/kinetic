//! Ropes that tire, part and fly against hand figures.

use kn_physics::{Anchor, Grip, JointDesc, JointKind, RopeDesc, Sense, Settings, Sheave};
use kn_units::Seconds;

use super::*;

fn m(x: f64) -> Meters {
    Meters::new(x)
}

fn laid(make: &Make, start: BodyId, sheaves: Vec<(BodyId, Sheave)>, end: BodyId, tension: f64) -> RopeDesc {
    RopeDesc {
        start: (start, Anchor::Point(DVec3::ZERO)),
        sheaves,
        end: (end, DVec3::ZERO),
        diameter: make.diameter,
        mass: KilogramsPerMeter::new(0.0),
        stiffness: make.stiffness,
        retardation: Seconds::new(0.01),
        tension: Newtons::new(tension),
    }
}

/// A 16 mm rope over a sheave of 25 diameters at a fifth of its strength, bent over 57.5 of its own diameters: `lg N` = 1.278 − 2.226 lg 125 + 6.241 lg 25 = 5.34,
/// 216,000 bends; over one of 15 it stands a quarter of that. Hoisted 1.5 m, three of its pieces have been bent once.
#[test]
fn a_rope_tires_by_each_bend_over_its_sheave() {
    let make = Make::wire(m(0.016));
    let stands = |over: f64| make.endures(m(over), Newtons::new(32e3), m(57.5 * 0.016));
    assert!((stands(0.4) / 216_300.0 - 1.0).abs() < 0.01, "{}", stands(0.4));
    assert!((stands(0.24) / stands(0.4) - 0.232).abs() < 0.01);

    let mut w = World::new(Settings::default());
    let steel = Material::STEEL;
    let frame =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), steel, Pose::at(DVec3::Y * 6.0))).unwrap();
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let disc = Shape::Cylinder { half_length: m(0.05), radius: m(0.19) };
    let disc = w.add_body(&BodyDesc::dynamic(disc, steel, Pose::new(DVec3::Y * 6.0, turn))).unwrap();
    w.ignore_contacts(frame, disc);
    let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    hinge.frame_parent = turn;
    w.add_joint(frame, disc, &hinge).unwrap();
    let mut lump = |x: f64, y: f64| {
        let side = (500.0 / steel.density.value()).cbrt();
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), steel, Pose::at(DVec3::new(x, y, 0.0))))
            .unwrap()
    };
    let (load, other) = (lump(0.2, 2.0), lump(-0.2, 5.0));
    let rim = Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: m(0.2),
        sense: Sense::Negative,
        grip: Grip::Turns,
        turns: 0,
    };
    let weight = 500.0 * 9.806_65;
    let rope = w.add_rope(&laid(&make, other, vec![(disc, rim)], load, weight)).unwrap();
    let mut cable = Cable::new(rope, make, vec![m(0.4)]);
    for _ in 0..240 {
        let at = w.pose(other).unwrap().position;
        // Its load comes up by half g over two weights.
        w.apply_force(other, DVec3::NEG_Y * (0.6 * weight), at);
        assert!(cable.step(&mut w).is_none());
        w.step();
    }
    let rose = w.pose(load).unwrap().position.y - 2.0;
    let (used, _) = cable.worn();
    let bent = cable.used.iter().filter(|&&u| u > 0.0).count();
    let one = 1.0 / make.endures(m(0.4), Newtons::new(1.23 * weight), m(4.0));
    println!("{rose} m, {bent} pieces, {used:e} against {one:e}");
    let pieces = f64::from(u32::try_from(bent).unwrap());
    assert!((pieces - rose / PIECE).abs() <= 1.0 && bent >= 2);
    assert!((used / one - 1.0).abs() < 0.3);
}

/// Pulled 5 kN harder a second, a 16 mm wire rope parts at its 161 kN and a 28 mm nylon one at its 165, four metres each: the wire's ends come back at 48 m/s with 4.8 kJ between them,
/// the nylon's at 245 with 60. One that has used nine tenths of its bends goes at a third of its strength.
#[test]
fn a_parted_rope_whips_back() {
    let parts = |make: Make, aged: f64| {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let block = Shape::cuboid(DVec3::splat(0.5));
        let post = w.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::at(DVec3::ZERO))).unwrap();
        let load = w.add_body(&BodyDesc::dynamic(block, Material::STEEL, Pose::at(DVec3::X * 4.0))).unwrap();
        let rope = w.add_rope(&laid(&make, post, Vec::new(), load, 100.0)).unwrap();
        let mut cable = Cable::new(rope, make, Vec::new());
        cable.age(&w, aged);
        for k in 0..240_u32 * 40 {
            let at = w.pose(load).unwrap().position;
            w.apply_force(load, DVec3::X * (5e3 * f64::from(k) / 240.0), at);
            w.step();
            if let Some(parted) = cable.step(&mut w) {
                assert!(cable.worn().1 && w.rope_tension(rope, 0).is_none() && cable.step(&mut w).is_none());
                let ends = parted.ends.map(|e| w.velocity(e.unwrap()).unwrap().0.x);
                assert!((ends[0] + parted.speed.value()).abs() < 1e-9 && (ends[1] - parted.speed.value()).abs() < 1e-9);
                w.step();
                assert_eq!(w.faults(), 0);
                return parted;
            }
        }
        panic!("held");
    };
    let wire = parts(Make::wire(m(0.016)), 0.0);
    let nylon = parts(Make::nylon(m(0.028)), 0.0);
    println!("{wire:?}\n{nylon:?}");
    for (one, pull, speed, work) in [(wire, 161.3e3, 48.3, 4.8e3), (nylon, 164.6e3, 245.0, 77e3)] {
        assert!(
            (one.pull.value() / pull - 1.0).abs() < 0.01 && (one.speed.value() / speed - 1.0).abs() < 0.02,
            "{one:?}"
        );
        assert!((one.work.value() / work - 1.0).abs() < 0.15, "{one:?}");
    }
    let worn = parts(Make::wire(m(0.016)), 0.9);
    assert!((worn.pull.value() / 161.3e3 - 0.344).abs() < 0.02, "{worn:?}");
}
