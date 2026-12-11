//! A rope's bookkeeping against hand calculations: a drum paying out, a span swinging round a rim, a rope slipping
//! at its capstan ratio.

use kn_body::Pose;
use kn_math::{DQuat, DVec3};
use kn_units::{Meters, Newtons, Seconds};

use crate::{Anchor, Drum, Grip, Rope, RopeDesc, Sense, Sheave};

/// Bodies: 0 the drum or anchor, 1 the sheave, 2 the end.
fn desc(start: Anchor, sheaves: Vec<(usize, Sheave)>, end: DVec3) -> RopeDesc<usize> {
    RopeDesc {
        start: (0, start),
        sheaves,
        end: (2, end),
        diameter: Meters::new(0.04),
        stiffness: Newtons::new(1.9e7),
        retardation: Seconds::new(0.0),
        tension: Newtons::new(0.0),
    }
}

fn sheave(radius: f64, grip: Grip) -> Sheave {
    Sheave { centre: DVec3::ZERO, axis: DVec3::Z, radius: Meters::new(radius), sense: Sense::Negative, grip }
}

/// A drum of 0.37 m centreline radius turned 0.5 rad the way it pays out gives its span 0.185 m of rope and takes
/// as much off its spool.
#[test]
fn a_drum_turning_pays_out_its_radius_times_its_turn() {
    let drum = Drum {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(0.37),
        width: Meters::new(0.8),
        spooled: Meters::new(30.0),
        sense: Sense::Negative,
    };
    let d = desc(Anchor::Drum(drum), Vec::new(), DVec3::ZERO);
    let mut turn = 0.0;
    let pose = |turn: f64| {
        move |b: usize| match b {
            0 => Pose::new(DVec3::ZERO, DQuat::from_rotation_z(turn)),
            _ => Pose::at(DVec3::new(20.0, 0.37, 0.0)),
        }
    };
    let mut rope = Rope::new(&d, pose(turn));
    let free = rope.segments.first().map_or(0.0, |s| s.free);
    assert!((free - 20.0).abs() < 1e-9);
    // Clockwise about z is the rope's travel over the top towards +x: a negative turn pays out.
    turn -= 0.5;
    rope.advance(pose(turn));
    let paid = rope.segments.first().map_or(0.0, |s| s.free) - free;
    assert!((paid - 0.185).abs() < 1e-12, "{paid}");
    assert!((rope.spooled() - (30.0 - 0.185)).abs() < 1e-12);
}

/// Over a sheave fixed in place the rope cannot slide, so as its end swings round the sheave the rope between its
/// two made-fast ends stays the same: the two spans' free lengths plus the arc on the rim.
#[test]
fn a_span_swinging_round_a_fixed_rim_keeps_the_rope_between_its_ends() {
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, sheave(0.5, Grip::Turns))], DVec3::ZERO);
    let pose = |swing: f64| {
        move |b: usize| match b {
            0 => Pose::at(DVec3::new(-10.0, 0.5, 0.0)),
            1 => Pose::IDENTITY,
            _ => Pose::at(DVec3::new(0.5 + 3.0 * kn_math::det::sin(swing), -3.0 * kn_math::det::cos(swing), 0.0)),
        }
    };
    let mut rope = Rope::new(&d, pose(0.0));
    let total =
        |r: &Rope<usize>, swing: f64| r.segments.iter().map(|s| s.free).sum::<f64>() + 0.5 * r.wrap(1, &pose(swing));
    let before = total(&rope, 0.0);
    assert!((before - (10.0 + 0.5 * core::f64::consts::FRAC_PI_2 + 3.0)).abs() < 1e-9);
    for k in 1..=20 {
        let swing = 0.02 * f64::from(k);
        rope.advance(pose(swing));
        assert!((total(&rope, swing) - before).abs() < 1e-9, "{} at {swing}", total(&rope, swing) - before);
    }
}

/// Over a fixed bar of `μ = 0.2` wrapped half a turn the capstan ratio is `e^{0.2 π} = 1.874`. Solved tensions of
/// 1 kN and 3 kN start it slipping towards the tight side; once slipping, the rope its solve says slid out of the
/// slack span (2 mm) is moved to the tight one; when that rate turns back, it holds again.
#[test]
fn a_rope_slips_over_a_bar_past_its_capstan_ratio() {
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, sheave(0.5, Grip::Slides { friction: 0.2 }))], DVec3::ZERO);
    let pose = |b: usize| match b {
        0 => Pose::at(DVec3::new(-0.5, -4.0, 0.0)),
        1 => Pose::IDENTITY,
        _ => Pose::at(DVec3::new(0.5, -4.0, 0.0)),
    };
    let mut rope = Rope::new(&d, pose);
    assert!((rope.wrap(1, &pose) - core::f64::consts::PI).abs() < 1e-12);
    let h = 1.0 / 240.0;
    for (s, t) in rope.segments.iter_mut().zip([1000.0, 3000.0]) {
        s.lambda = t * h;
        s.lambda_step = h;
    }
    rope.advance(pose);
    assert!((rope.nodes.get(1).map_or(0.0, |n| n.ratio) - (0.2 * core::f64::consts::PI).exp()).abs() < 1e-12);
    assert_eq!(rope.nodes.get(1).map(|n| n.slip), Some(1));
    let frees: Vec<f64> = rope.segments.iter().map(|s| s.free).collect();
    if let Some(s) = rope.segments.first_mut() {
        s.slide = 0.002 / h;
    }
    rope.advance(pose);
    let moved = |i: usize| rope.segments.get(i).map_or(0.0, |s| s.free) - frees.get(i).copied().unwrap_or(0.0);
    assert!((moved(0) + 0.002).abs() < 1e-12 && (moved(1) - 0.002).abs() < 1e-12);
    if let Some(s) = rope.segments.first_mut() {
        s.slide = -0.001 / h;
    }
    rope.advance(pose);
    assert_eq!(rope.nodes.get(1).map(|n| n.slip), Some(0));
}
