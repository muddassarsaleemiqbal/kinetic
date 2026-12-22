//! A strapped crate on a deck against hand figures.

use kn_physics::{BodyDesc, Material, Pose, Settings, Shape};
use kn_units::Kilograms;

use super::*;

const G: f64 = 9.806_65;
/// Planed wood on wood, EN 12195-1's sawn timber on a timber floor.
const RUB: f64 = 0.45;

/// A 1 t crate 1.2 m wide and 1 m high on a deck that slopes by `slope` (its tangent), a strap of 25 kN over it from side to side down to anchors under its edges, over corners `round`.
fn strapped(slope: f64, round: f64) -> (World, Lashing) {
    let mut w = World::new(Settings::default());
    let wood = Material { friction: RUB, ..Material::WOOD };
    let turn = kn_math::DQuat::from_rotation_z(det::atan2(slope, 1.0));
    let lie = |at: DVec3| Pose { position: turn * at, rotation: turn };
    let deck =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(6.0, 0.2, 2.5)), wood, lie(DVec3::Y * -0.1))).unwrap();
    let volume = 1.2;
    let heavy = Material { density: Kilograms::new(1000.0) / kn_units::CubicMeters::new(volume), ..wood };
    let crate_ =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(1.0, 1.0, 1.2)), heavy, lie(DVec3::Y * 0.5))).unwrap();
    let edges = [0.6, -0.6].map(|z| Edge { at: DVec3::new(0.0, 0.5, z), radius: Meters::new(round) });
    let anchors = [0.6, -0.6].map(|z| DVec3::new(0.0, 0.1, z));
    let web = Web::polyester(Newtons::new(25e3));
    let strap = Lashing::new(&w, [deck, crate_], anchors, edges.to_vec(), web).unwrap();
    (w, strap)
}

fn run(w: &mut World, strap: &mut Lashing, steps: usize) -> f64 {
    let from = w.pose(strap.bodies[1]).unwrap().position;
    for _ in 0..steps {
        strap.step(w).unwrap();
        w.step();
    }
    (w.pose(strap.bodies[1]).unwrap().position - from).length()
}

/// Ratcheted to 5 kN on one side it holds half that on the other, 7.5 kN down in all; the crate then stays on a slope of
/// `tan θ` = 0.45 (1 + 7.5 / (9.81 cos θ)), 0.89, where without it it slides past 0.45.
#[test]
fn a_strap_holds_a_crate_by_what_it_presses_it_down() {
    let (mut w, mut strap) = strapped(0.0, 0.03);
    strap.ratchet(&w, Newtons::new(5e3));
    let [first, over, last] = [0, 1, 2].map(|i| strap.pulls().nth(i).unwrap().value());
    assert!((first - 5e3).abs() < 1.0 && (last / first - 0.5).abs() < 0.01, "{first} {over} {last}");
    assert!((over / first - 0.707).abs() < 0.01);
    assert!(run(&mut w, &mut strap, 240) < 2e-3);

    for (slope, tight, slides) in [(0.43, false, false), (0.48, false, true), (0.85, true, false), (0.96, true, true)] {
        let (mut w, mut strap) = strapped(slope, 0.03);
        if tight {
            strap.ratchet(&w, Newtons::new(5e3));
        }
        let went = run(&mut w, &mut strap, 240);
        assert_eq!(went > 5e-3, slides, "{slope} {tight}: {went}");
        let _ = G;
    }
}

/// A crate that settles 10 mm into its dunnage lets out 20 mm of a strap 3.2 m long that stretches 1 % at 5 kN: 32 mm, so two thirds of its pull go. Dragged to and fro
/// over cut plate it is sawn through; over a protector it is not.
#[test]
fn a_strap_goes_slack_as_its_load_settles_and_saws_through_on_a_sharp_edge() {
    let (mut w, mut strap) = strapped(0.0, 0.03);
    strap.ratchet(&w, Newtons::new(5e3));
    let pull = |s: &Lashing| s.pulls().map(Newtons::value).sum::<f64>() / 3.0;
    let before = pull(&strap);
    let load = strap.bodies[1];
    let shift = |w: &mut World, y: f64| {
        let at = w.pose(load).unwrap();
        let to = Pose { position: at.position + DVec3::Y * y, ..at };
        w.teleport(load, to, DVec3::ZERO, DVec3::ZERO).unwrap();
    };
    shift(&mut w, -0.01);
    strap.step(&mut w).unwrap();
    let after = pull(&strap);
    let lost = 25e3 * 20.0 * 0.02 / 3.0 / 3.2;
    println!("{before} {after} {lost}");
    assert!(after < 0.5 * before && !strap.worn().1);

    for (round, cut) in [(0.5e-3, true), (0.03, false)] {
        let (w, mut strap) = strapped(0.0, round);
        for _ in 0..60 {
            strap.ratchet(&w, Newtons::new(20e3));
            strap.slack = strap.slack.iter().map(|s| s * 1.02).collect();
        }
        assert_eq!(strap.worn().0 > 0.5, cut, "{round}: {:?}", strap.worn());
    }
}
