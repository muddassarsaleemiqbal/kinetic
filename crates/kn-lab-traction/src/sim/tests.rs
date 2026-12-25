//! What the keys do to the bench, that a frame steps it, and that what is drawn stands where it should.

use kn_stress::traction::bench::car::Kind as Vehicle;
use kn_stress::traction::bench::flat::Specimen;
use kn_stress::traction::bench::rail::{Load, Tread};

use super::{Act, Kind, Lab, Monster, Rig, Station, Work};
use crate::palette::Tone;
use crate::{cars, ground, props, rails};

#[test]
fn bench_one_takes_its_keys_and_draws_the_same_things_whatever_it_shows() {
    let mut lab = Lab::new();
    let count = |lab: &Lab| props::props(&lab.rig, 1.0).len();
    let drawn = count(&lab);
    assert!(drawn > 0);
    for act in [Act::Ground, Act::Sweep, Act::More, Act::Deflate, Act::Wear, Act::Puncture, Act::Ground, Act::Ground] {
        assert!(!lab.act(act));
        for _ in 0..30 {
            lab.frame();
        }
        assert_eq!(count(&lab), drawn, "{act:?}");
    }
    let Rig::Tyre(rig) = &lab.rig else { unreachable!() };
    assert!(rig.reading().mud.is_some());
    assert!(lab.act(Act::Next));
    lab.build();
    assert_eq!(lab.tyre.0, Specimen::Truck);
    assert!(lab.frames.is_empty() && !lab.act(Act::Bench(10)));
}

#[test]
fn bench_six_steps_through_its_scenes_and_sizes() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(6)));
    lab.build();
    assert!(!lab.act(Act::Less));
    assert!(lab.act(Act::More) && lab.act(Act::Less));
    for kind in [Kind::Crawlers, Kind::Train, Kind::Plough] {
        assert_eq!(lab.scene, (kind, 0));
        lab.build();
        lab.frame();
        assert_eq!(lab.frames.len(), 1);
        assert!(lab.rig.subject().is_some());
        assert!(!lab.rig.views().is_empty());
        assert!(lab.act(Act::Next));
    }
    assert_eq!(lab.scene.0, Kind::Crawlers);
}

#[test]
fn bench_two_takes_its_vehicles_through_their_tests() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(2)));
    // Each test's own keys build it again, the others leave it: speed, wet or what steadies it, worn or what is towed, ABS or the latch.
    let none = [false; 4];
    let tow = [true, true, true, true];
    let speed = [true, false, false, false];
    let wet = [false, true, false, false];
    let shod = [false, true, true, false];
    let struck = [true, false, true, false];
    let round = [speed, none, [false, true, true, true], none, none, none, none, wet, struck, shod, struck, tow];
    for (n, keys) in round.into_iter().enumerate() {
        lab.build();
        lab.frame();
        assert!(!lab.rebuild && lab.rig.round().len() == if keys == tow { 6 } else { 4 } && lab.rig.rails().is_none());
        let Rig::Cars(cars) = &lab.rig else { unreachable!() };
        let (marks, cones) = cars::layout(cars);
        // The ferry's quay ends after two.
        assert!(marks.len() > if cars.edge().is_some() { 1 } else { 40 });
        // ISO 3888-2's lanes of 12, 11 and 12 m have a cone every 3 m or so on either side.
        assert_eq!(cones.len(), if n == 0 { 2 * (5 + 5 + 5) } else { 0 });
        assert_eq!([Act::More, Act::Ground, Act::Wear, Act::Puncture].map(|a| lab.act(a)), keys);
        assert!(lab.act(Act::Sweep));
    }
    let kind = lab.garage.kind;
    assert!(lab.act(Act::Next) && lab.garage.kind != kind);
}

/// The articulated truck goes through its own tests, the axle that locks on a key.
#[test]
fn bench_twos_articulated_truck_has_its_own_tests() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(2)));
    lab.build();
    while lab.garage.kind != Vehicle::Artic {
        assert!(lab.act(Act::Next));
    }
    let mut said = Vec::new();
    for _ in 0..8 {
        lab.build();
        lab.frame();
        let Rig::Cars(cars) = &lab.rig else { unreachable!() };
        assert!(!lab.rebuild && lab.rig.round().len() == 10);
        said.push(super::cars::lines(cars)[0].0.clone());
        lab.act(Act::Puncture);
        lab.act(Act::Sweep);
    }
    println!("{said:#?}");
    let kept = [
        "lane change",
        "round 50 m",
        "stop from 100",
        "20° slope",
        "packed snow, summer tyres",
        "wet bend, its drive axle",
        "trailer's red line torn",
        "12.5 m circle",
        "yours",
    ];
    assert!(kept.iter().zip(&said).all(|(what, s)| s.contains(what)));
    // The same truck with milk in it.
    assert!(lab.act(Act::Next) && lab.garage.kind == Vehicle::Tanker);
    lab.build();
    lab.frame();
    let Rig::Cars(cars) = &lab.rig else { unreachable!() };
    assert!(super::cars::lines(cars).iter().any(|(line, _)| line.contains("its milk")));
}

#[test]
fn bench_three_drives_its_crawlers_and_puts_a_track_back() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(3)));
    for _ in 0..3 {
        lab.build();
        // Drawn before its first frame, then moved.
        let drawn = props::props(&lab.rig, 1.0);
        lab.frame();
        assert!(lab.rig.views().iter().all(|v| v.soil.is_some()) && lab.rig.round().len() == 2);
        assert_eq!(props::props(&lab.rig, 1.0).len(), drawn.len());
        // The hull is shown whole by what the machine says of itself.
        let moving = lab.rig.moving();
        assert!(moving.iter().all(|(_, m)| m.clad.len() == 1 && m.pieces.len() > 5) && moving.len() == 1);
        // Each wheel's shoes, roller and bar; on either track an idler, three spans of six pieces and 24 grousers.
        let Rig::Crawl(rig) = &lab.rig else { unreachable!() };
        assert_eq!(drawn.len(), 3 * rig.reading().loads.len() + 2 * (1 + 18 + 24));
        let keys = [Act::Puncture, Act::Deflate, Act::Wear, Act::Ground, Act::Sweep];
        assert_eq!(keys.map(|a| lab.act(a)), [false, false, false, true, true]);
        assert!(lab.act(Act::Next));
    }
}

#[test]
fn bench_four_pulls_on_concrete_and_loam_and_ploughs() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(4)));
    for work in [Work::Concrete, Work::Loam, Work::Plough, Work::Stony, Work::Harrow] {
        lab.build();
        assert_eq!(lab.yard.work, work);
        lab.frame();
        assert!(lab.rig.views().iter().all(|v| v.soil.is_some()) && lab.rig.round().len() == 4 && !lab.rebuild);
        assert!(lab.act(Act::Deflate) && !lab.act(Act::Deflate) && lab.act(Act::Inflate));
        if work == Work::Loam {
            // There are no shares and no accumulators on the test track, and the keys do not wait for the plough's.
            assert!(!lab.act(Act::Puncture) && !lab.act(Act::Wear));
        }
        if work == Work::Plough {
            let Rig::Farm(farm) = &lab.rig else { panic!("no farm") };
            assert!(farm.lines(&lab.yard).iter().any(|(l, _)| l.contains("shares worn 0.0 mm")));
        }
        if work == Work::Stony {
            // What holds the plough's legs builds it anew; a leak and worn shares do not.
            assert!(lab.act(Act::Ground) && !lab.act(Act::Puncture) && !lab.act(Act::Wear));
            lab.frame();
            let Rig::Farm(farm) = &lab.rig else { panic!("no farm") };
            assert!(farm.lines(&lab.yard).iter().any(|(l, _)| l.contains("shares worn 5.0 mm")));
        }
        if work == Work::Harrow {
            // A seized gang does not build it anew.
            assert!(!lab.act(Act::Puncture));
            lab.frame();
            let Rig::Farm(farm) = &lab.rig else { panic!("no farm") };
            assert!(farm.lines(&lab.yard).iter().any(|(l, _)| l.contains("24 discs")));
        }
        assert!(lab.act(Act::Next));
    }
    // The baler after them: on the level and up its hill, it blocks and bales on.
    lab.build();
    assert_eq!((lab.yard.work, lab.rig.round().len()), (Work::Bale, 2));
    assert!([Act::Puncture, Act::Wear, Act::Check, Act::Sweep].iter().all(|&a| !lab.act(a)) && lab.act(Act::Ground));
    lab.build();
    lab.frame();
    let Rig::Farm(farm) = &lab.rig else { panic!("no farm") };
    assert!(farm.lines(&lab.yard)[0].0.contains("a round baler up a hill of one in four: baling"));
    assert!(lab.act(Act::Next));
    // The sprayer after them: over its ruts, then with its boom pinned, and its tip folded on a post.
    lab.build();
    assert_eq!((lab.yard.work, lab.rig.round().len()), (Work::Spray, 2));
    (0..60 * 15).for_each(|_| lab.frame());
    let said = |lab: &Lab| match &lab.rig {
        Rig::Farm(farm) => farm.lines(&lab.yard).into_iter().map(|(l, _)| l).collect::<Vec<_>>().join("; "),
        _ => String::new(),
    };
    assert!(said(&lab).contains("over ruts: spraying at 8.0 km/h"), "{}", said(&lab));
    assert!([Act::Wear, Act::Ground, Act::Puncture].iter().all(|&a| !lab.act(a)));
    let mut folded = false;
    for _ in 0..60 * 5 {
        lab.frame();
        folded |= said(&lab).contains("a tip has folded back");
    }
    assert!(folded && said(&lab).contains("PINNED"), "{}", said(&lab));
    assert!(lab.act(Act::Next) && lab.yard.work == Work::Concrete);
}

#[test]
fn bench_five_steps_through_its_stations_and_starts_a_finished_run_again() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(5)));
    let stations = [
        Station::Sway,
        Station::Leaves,
        Station::Climb,
        Station::Turnout,
        Station::Shunt,
        Station::Diamond,
        Station::Ride,
        Station::Siding,
        Station::Weather,
        Station::HotBox,
        Station::Road,
    ];
    for station in stations {
        lab.build();
        assert_eq!(lab.railway.station, station);
        lab.frame();
        assert_eq!(lab.rig.views().len(), 1);
        assert!(lab.rig.rails().is_some() && !lab.rig.round().is_empty() && !lab.rebuild);
        // The lone wheelset is built again at its new speed or tread, and the wagon on its springs at its new speed, load or
        // track, the welded track with other ends to its rails; the others take their keys as they run.
        let built = [Act::More, Act::Ground, Act::Sweep, Act::Wear].map(|a| lab.act(a));
        let (lone, rides) = (station == Station::Sway, station == Station::Ride);
        let hot = station == Station::Weather;
        let worn =
            lone || rides || matches!(station, Station::Diamond | Station::Siding | Station::HotBox | Station::Road);
        assert_eq!(built, [lone || rides, rides || hot || station == Station::Road, hot, worn]);
        assert!(lab.act(Act::Next));
    }
    // Eighty get on a coach on air, and then a spring of its splits: each shows.
    lab.railway.station = Station::Ride;
    lab.railway.ride.load = Load::Air;
    lab.build();
    let shown = |lab: &Lab| {
        let Rig::Railway(run) = &lab.rig else { unreachable!() };
        run.lines()
    };
    let lines = shown(&lab).len();
    assert!(!lab.act(Act::Sweep) && !lab.act(Act::Sweep));
    for _ in 0..120 {
        lab.frame();
    }
    assert!(shown(&lab).iter().any(|(text, tone)| text.starts_with("front air") && *tone == Tone::Bad) && lines == 7);
    lab.railway.station = Station::Sway;
    // Worn and at 90 km/h or more, it derails; five seconds on the sleepers and it starts again.
    lab.railway.sway = (40.0, Tread::Hollow);
    lab.build();
    let mut frames = 0;
    while !lab.rebuild {
        lab.frame();
        frames += 1;
        assert!(frames < 1200);
    }
    assert!(frames > 300);
}

#[test]
fn the_trains_rails_lie_under_its_wheels() {
    let Some(Monster::Train(train)) = Monster::new(Kind::Train, 0) else { unreachable!() };
    let strips = rails::strips(train.network());
    // An approach, six turnouts of two routes and a run-out, each two rails and a bed; on each route the frog breaks a rail
    // in two and a check rail lies by the other.
    assert_eq!(strips.len(), 14 * 3 + 12 * 2);
    // Standard gauge between the rail heads' inner faces, at the track's height.
    let (_, points, _) = strips.first().unwrap();
    let inner = points[0][2].abs().min(points[1][2].abs());
    assert!((f64::from(inner) - 0.7175).abs() < 1e-6 && points[0][1].abs() < 1e-6);
    // Each faces up.
    for (_, points, triangles) in &strips {
        for t in triangles.as_chunks::<3>().0 {
            let [a, b, c] = t.map(|i| bevy::prelude::Vec3::from(points[usize::try_from(i).unwrap()]));
            assert!((b - a).cross(c - a).y > 0.0, "{a} {b} {c}");
        }
    }
}

#[test]
fn the_leaves_on_a_rail_face_up_only() {
    use bevy::mesh::{Mesh, VertexAttributeValues};
    let mesh = rails::leaves_mesh(30.0);
    let Some(VertexAttributeValues::Float32x3(ways)) = mesh.attribute(Mesh::ATTRIBUTE_NORMAL) else { unreachable!() };
    assert!(ways.len() == 4 && ways.iter().all(|way| *way == [0.0, 1.0, 0.0]), "{ways:?}");
}

#[test]
fn the_ground_is_drawn_round_the_machines_or_round_the_camera_when_they_spread() {
    let near = ground::window(&[[10.0, 0.0], [20.0, 4.0]], [0.0, 0.0]);
    assert_eq!((near.middle, near.side), ([15.0, 2.0], 40.0));
    let spread = ground::window(&[[0.0, 0.0], [900.0, 0.0]], [400.0, 0.0]);
    assert_eq!((spread.middle, spread.side, spread.quad), ([400.0, 0.0], 160.0, 1.0));
}

#[test]
fn bench_eight_parks_its_tipper_on_any_slope_with_either_load() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(8)));
    for _ in 0..3 {
        lab.build();
        lab.frame();
        assert!(!lab.rebuild && lab.rig.round().len() == 4 && lab.rig.subject().is_some());
        assert_eq!([Act::Less, Act::Next, Act::Ground].map(|a| lab.act(a)), [true, true, false]);
        assert!(crate::panel::lines(&lab).len() > 3);
    }
}

#[test]
fn bench_seven_pushes_its_corner_every_way() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(7)));
    for n in 0..4 {
        lab.build();
        lab.frame();
        assert!(!lab.rebuild && lab.rig.round().len() == 1 && lab.rig.views().len() == 1);
        // The rod's end, the arm's tilt and the dried ball build it again; what is another bench's does not.
        let keys = [Act::More, Act::Less, Act::Ground, Act::Ground, Act::Wear, Act::Wear, Act::Puncture];
        assert_eq!(keys.map(|a| lab.act(a)), [true, true, true, true, true, true, false]);
        assert!(lab.act(Act::Sweep) && lab.act(Act::Next), "{n}");
        assert!(crate::panel::lines(&lab).len() > 5);
    }
}

#[test]
fn bench_nine_has_its_hauler_in_a_drivers_hands() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(9)));
    for _ in 0..2 {
        lab.build();
        lab.frame();
        // Its keys go to its driver, and only cold or warm oil or another load builds it again.
        let keys = [Act::Less, Act::Ground, Act::Puncture, Act::Check, Act::Check, Act::More, Act::Inflate, Act::Sweep];
        assert_eq!(keys.map(|a| lab.act(a)), [false; 8]);
        lab.frame();
        let Rig::Haul(rig) = &lab.rig else { panic!("bench 9 is the hauler") };
        let hands = rig.hands();
        assert!(hands.parks && !hands.retards && !hands.off && hands.tips > 0.0 && rig.sheared());
        assert!(!crate::haul::own(&lab.rig).is_empty() && rig.laden() > 21.9);
        assert!(!lab.rebuild && lab.rig.subject().is_some() && crate::panel::lines(&lab).len() > 6);
        assert!(lab.act(Act::Next));
    }
    // Wet clay, then nothing.
    assert!(lab.act(Act::Wear) && lab.act(Act::Wear));
    lab.build();
    let Rig::Haul(rig) = &lab.rig else { panic!("bench 9 is the hauler") };
    assert!(rig.laden() == 0.0 && rig.parts().is_some_and(|p| p.bed.is_some_and(|b| b.load.is_none())));
}
