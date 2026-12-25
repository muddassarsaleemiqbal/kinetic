use super::{PartKind, Phase, Plan, RoadTrain, Size, TrainReading};
use crate::save::go_on;

/// Four wagons (5,560 parts), 40 cylinders and 100 circuits.
const SMALL: Size = Size { wagons: 4, rigs: 1, zones: 2 };

/// How many parts the last wagon of a small train is drawn with, and where along its road; every body it was made of is
/// there.
fn drawn(scene: &RoadTrain) -> (usize, f64) {
    let parts = scene.parts();
    let count = |kind| parts.iter().filter(|p| p.key.1 == kind).count();
    assert_eq!((count(PartKind::Chassis), count(PartKind::Wheel)), (4, 16));
    let last = parts.iter().rfind(|p| p.key.1 == PartKind::Chassis).unwrap();
    (last.key.3, last.pose.position.x)
}

/// A visit from 2.4 km, and the way back in until the vehicle's welds are checked again. It goes from LOD3 to LOD0 and
/// back and in again a tier at a time, and:
///
/// - no change of tier moves it: every frame it goes as far as its speed takes it, to 5 mm (at 30 Hz, a frame is half a step);
/// - nor what is drawn of it: at every tier its four wagons and sixteen wheels are there, and its last wagon goes as far
///   as the cab does, to 2 cm;
/// - its breaks come back with it, and its worst weld, the broken wagon's, takes standing the load it took when its
///   frames were dropped on the way out, rolling and pulled, to 5 %;
/// - its batteries give through the time it is far what they gave a second while it was near, to 2 % (nobody throws a
///   switch there), and its fuel only ever falls.
#[test]
fn a_vehicle_left_and_met_again_is_the_one_that_was_left() {
    let mut scene = RoadTrain::new(1, SMALL, Plan { from: 2_400.0, stay: 4.0 }).unwrap();
    let mut tiers = vec![3];
    let mut last = scene.reading();
    let mut tail = drawn(&scene);
    // The least and the most its worst weld was worked at on the way out: rolling off, it jolts.
    let mut left = (f64::INFINITY, 0.0_f64);
    // The charge and the frame at each end of the time it is near and at rest on its way out, and since it came back.
    let (mut near, mut back) = ([(0.0, 0); 2], 0);
    let mut met = TrainReading::default();
    for frame in 0..14_000_i32 {
        scene.frame();
        let r = scene.reading();
        assert_eq!((scene.wrong(), scene.faults()), (None, (0, 0)), "frame {frame}");
        let went = r.at - last.at - 0.5 * (r.speed + last.speed) / 60.0;
        assert!(went.abs() < 5e-3, "frame {frame}, LOD{} to LOD{}: {went} m off", last.tier, r.tier);
        assert!(r.fuel <= last.fuel, "frame {frame}");
        let end = drawn(&scene);
        // With its end gone its middle is another.
        let whole = end.0 == tail.0;
        assert!(
            !whole || (end.1 - tail.1 - (r.at - last.at)).abs() < 0.02,
            "frame {frame}: the last wagon drawn at {end:?} after {tail:?}"
        );
        tail = end;
        if tiers.last() != Some(&r.tier) {
            tiers.push(r.tier);
        }
        if r.tier == 1 && r.phase == Phase::Leaving {
            left = (left.0.min(r.worst), left.1.max(r.worst));
        }
        if r.tier == 2 && r.phase == Phase::Leaving {
            near = [if near[0].1 == 0 { (r.charge, frame) } else { near[0] }, (r.charge, frame)];
        }
        back += i32::from(r.visits == 1 && r.tier == 2);
        if back == 8 {
            let rate = |a: (f64, i32), b: (f64, i32)| (a.0 - b.0) * 60.0 / f64::from(b.1 - a.1);
            let (there, away) = (rate(near[0], near[1]), rate(near[1], (r.charge, frame)));
            assert!(there > 1.0 && (away / there - 1.0).abs() < 0.02, "{away} C/s away, {there} C/s near");
        }
        last = r;
        if r.visits == 1 && r.tier == 1 && r.speed.abs() < 1e-3 && r.worst > 0.0 {
            met = r;
            break;
        }
    }
    assert_eq!(tiers, [3, 2, 1, 0, 1, 2, 3, 2, 1]);
    assert!(met.broken == 19 && met.pieces == (0, 1), "{met:?}");
    assert!(left.0 < met.worst && met.worst < left.1, "{} of ultimate, {left:?} before", met.worst);
    assert!(left.1 < 1.35 * left.0, "{left:?} of ultimate on the way out");
}

/// Saved with its bodies being built off the thread, and again on the frame its end breaks off with new frames being
/// built, it goes on bit for bit.
#[test]
fn the_vehicle_goes_on_bit_for_bit_from_a_save() {
    let build = || RoadTrain::new(1, SMALL, Plan { from: 500.0, stay: 4.0 }).unwrap();
    let broken = {
        let mut scene = build();
        let mut frames = 0;
        while scene.reading().broken == 0 && frames < 4_000 {
            scene.frame();
            frames += 1;
        }
        frames
    };
    for (before, after) in [(60, 90), (broken, 30)] {
        let r = go_on(build(), build(), before, after).unwrap();
        assert_eq!(r.after[0], r.after[1], "after {before} frames");
    }
}
