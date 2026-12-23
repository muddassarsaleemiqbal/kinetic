//! A rope's bookkeeping against hand calculations: a drum paying out, a span swinging round a rim, a rope slipping
//! at its capstan ratio.

use kn_body::Pose;
use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerMeter, Meters, Newtons, Seconds};

use crate::{Anchor, Drum, Grip, Rope, RopeDesc, Sense, Sheave};

/// Bodies: 0 the drum or anchor, 1 the sheave, 2 the end.
fn desc(start: Anchor, sheaves: Vec<(usize, Sheave)>, end: DVec3) -> RopeDesc<usize> {
    RopeDesc {
        start: (0, start),
        sheaves,
        end: (2, end),
        diameter: Meters::new(0.04),
        mass: KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(1.9e7),
        retardation: Seconds::new(0.0),
        tension: Newtons::new(0.0),
    }
}

fn sheave(radius: f64, grip: Grip) -> Sheave {
    Sheave { centre: DVec3::ZERO, axis: DVec3::Z, radius: Meters::new(radius), sense: Sense::Negative, grip, turns: 0 }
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

/// A sheave of 0.3 m the rope hardly bends over, 0.02 rad, that turns by 0.5 rad moves 0.15 m of rope from the span before it into the one after it. Only what lay on
/// it, 6 mm, had moved: a light one between two spans spun up to 200 m/s with its rope standing still (fuzz seed 1000000180).
#[test]
fn a_sheave_turns_its_rope_however_little_it_bends_it() {
    let over = sheave(0.3, Grip::Turns);
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, over)], DVec3::ZERO);
    let pose = |turn: f64| {
        move |b: usize| match b {
            0 => Pose::at(DVec3::new(-10.0, 0.2, 0.0)),
            1 => Pose::new(DVec3::ZERO, DQuat::from_rotation_z(turn)),
            _ => Pose::at(DVec3::new(10.0, 0.2, 0.0)),
        }
    };
    let mut rope = Rope::new(&d, pose(0.0));
    assert!((rope.wrap(1) - 0.02).abs() < 1e-4, "{}", rope.wrap(1));
    let free = |r: &Rope<usize>| [0, 1].map(|k| r.segments[k].free);
    let before = free(&rope);
    rope.advance(pose(-0.5));
    let after = free(&rope);
    assert!((before[0] - after[0] - 0.15).abs() < 1e-9 && (after[1] - before[1] - 0.15).abs() < 1e-9, "{after:?}");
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
    let total = |r: &Rope<usize>, _swing: f64| r.segments.iter().map(|s| s.free).sum::<f64>() + 0.5 * r.wrap(1);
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
    assert!((rope.wrap(1) - core::f64::consts::PI).abs() < 1e-12);
    let h = 1.0 / 240.0;
    for (s, t) in rope.segments.iter_mut().zip([1000.0, 3000.0]) {
        s.lambda = t * h;
        s.lambda_step = h;
    }
    rope.advance(pose);
    assert!((rope.nodes.get(1).map_or(0.0, |n| n.ratio) - (0.2 * core::f64::consts::PI).exp()).abs() < 1e-12);
    assert_eq!(rope.nodes.get(1).map(|n| n.slip), Some(1));
    let frees: Vec<f64> = rope.segments.iter().map(|s| s.free).collect();
    if let Some(s) = rope.segments.get_mut(1) {
        s.slide = 0.002 / h;
    }
    rope.advance(pose);
    let moved = |i: usize| rope.segments.get(i).map_or(0.0, |s| s.free) - frees.get(i).copied().unwrap_or(0.0);
    assert!((moved(0) + 0.002).abs() < 1e-12 && (moved(1) - 0.002).abs() < 1e-12);
    if let Some(s) = rope.segments.get_mut(1) {
        s.slide = -0.001 / h;
    }
    rope.advance(pose);
    assert_eq!(rope.nodes.get(1).map(|n| n.slip), Some(0));
}

/// A rope over a fixed bar of 0.5 m, arriving level over its top from the left and leaving to `end`, with `turns`
/// whole turns besides, at solved tensions of 1 kN (before) and 2 kN (after), `μ = 0.3`.
fn round_a_bar(turns: u32, end: DVec3) -> Rope<usize> {
    let bar = Sheave { turns, ..sheave(0.5, Grip::Slides { friction: 0.3 }) };
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, bar)], DVec3::ZERO);
    let pose = move |b: usize| match b {
        0 => Pose::at(DVec3::new(-10.0, 0.5, 0.0)),
        1 => Pose::IDENTITY,
        _ => Pose::at(end),
    };
    let mut rope = Rope::new(&d, pose);
    let h = 1.0 / 240.0;
    for (s, t) in rope.segments.iter_mut().zip([1000.0, 2000.0]) {
        s.lambda = t * h;
        s.lambda_step = h;
    }
    rope.advance(pose);
    rope
}

/// Review of round 7, finding 5: the wrap is counted in whole turns. Over the top and out level it wraps nothing; with
/// one turn besides, `2π`, a capstan ratio of `e^{0.6π}` = 6.59 that holds 2 kN against 1 kN; leaving a little below
/// level after a turn, just over `2π`; down the far side, a quarter turn, which a 2:1 pull slips past (`e^{0.15π}` =
/// 1.60).
#[test]
fn a_rope_wound_whole_turns_round_a_bar_wraps_them_all() {
    let tau = core::f64::consts::TAU;
    let wrap = |r: &Rope<usize>| r.wrap(1);
    let slip = |r: &Rope<usize>| r.nodes.get(1).map_or(9, |n| n.slip);
    let level = round_a_bar(0, DVec3::new(10.0, 0.5, 0.0));
    assert!(wrap(&level).abs() < 1e-12, "{}", wrap(&level));
    assert_eq!(slip(&level), 1);
    let once = round_a_bar(1, DVec3::new(10.0, 0.5, 0.0));
    assert!((wrap(&once) - tau).abs() < 1e-12, "{}", wrap(&once));
    assert!((once.nodes.get(1).map_or(0.0, |n| n.ratio) - (0.3 * tau).exp()).abs() < 1e-9);
    assert_eq!(slip(&once), 0);
    let past = round_a_bar(1, DVec3::new(10.0, 0.4, 0.0));
    assert!(wrap(&past) > tau && wrap(&past) < tau + 0.02, "{}", wrap(&past));
    let quarter = round_a_bar(0, DVec3::new(0.5, -10.0, 0.0));
    assert!((wrap(&quarter) - core::f64::consts::FRAC_PI_2).abs() < 1e-12);
    assert_eq!(slip(&quarter), 1);
}

/// The wrap is kept through the rope's moves, so an end swung round past a whole turn wraps more than `2π`, where the
/// arc between the tangent points alone drops back to nearly nothing.
#[test]
fn a_wrap_kept_through_a_swing_past_a_whole_turn_keeps_counting() {
    let bar = sheave(0.5, Grip::Slides { friction: 0.3 });
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, bar)], DVec3::ZERO);
    let pose = |y: f64| {
        move |b: usize| match b {
            0 => Pose::at(DVec3::new(-10.0, 0.5, 0.0)),
            1 => Pose::IDENTITY,
            _ => Pose::at(DVec3::new(10.0, y, 0.0)),
        }
    };
    // Leaving towards a point a little above the level line, the rope has gone round all but a sliver.
    let mut rope = Rope::new(&d, pose(0.6));
    let tau = core::f64::consts::TAU;
    let start = rope.wrap(1);
    assert!(start > tau - 0.02 && start < tau, "{start}");
    for k in 1..=10 {
        rope.advance(pose(0.6 - 0.02 * f64::from(k)));
    }
    let end = rope.wrap(1);
    assert!(end > tau && end < tau + 0.02, "{end}");
}

/// A capstan slipping when the rope runs out of slack span: the slack span stands 0.5 mm above its shortest and its
/// solve says 10 mm slid out. Review of round 7, finding 3: the tight span gains only the 0.5 mm the slack one gave up,
/// so the rope between the ends is kept (before, it gained the whole 10 mm).
#[test]
fn a_capstan_slipping_off_a_short_span_moves_only_the_rope_it_has() {
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, sheave(0.5, Grip::Slides { friction: 0.2 }))], DVec3::ZERO);
    let pose = |b: usize| match b {
        0 => Pose::at(DVec3::new(-0.5, -4.0, 0.0)),
        1 => Pose::IDENTITY,
        _ => Pose::at(DVec3::new(0.5, -4.0, 0.0)),
    };
    let mut rope = Rope::new(&d, pose);
    let h = 1.0 / 240.0;
    for (s, t) in rope.segments.iter_mut().zip([1000.0, 3000.0]) {
        s.lambda = t * h;
        s.lambda_step = h;
    }
    rope.advance(pose);
    assert_eq!(rope.nodes.get(1).map(|n| n.slip), Some(1));
    if let Some(s) = rope.segments.first_mut() {
        s.free = 1.5e-3;
    }
    if let Some(s) = rope.segments.get_mut(1) {
        s.slide = 0.01 / h;
    }
    let total = |r: &Rope<usize>| r.segments.iter().map(|s| s.free).sum::<f64>();
    let before = total(&rope);
    rope.advance(pose);
    assert!((total(&rope) - before).abs() < 1e-12, "made {} m of rope", total(&rope) - before);
    assert!((rope.segments.first().map_or(0.0, |s| s.free) - 1e-3).abs() < 1e-12);
}

/// Review of round 7, finding 4: a capstan that was slipping, whose rope has since gone slack (both spans' impulses
/// zero), moves no rope whatever residual its solve left, and holds again.
#[test]
fn a_slack_rope_does_not_slip_over_its_capstan() {
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, sheave(0.5, Grip::Slides { friction: 0.2 }))], DVec3::ZERO);
    let pose = |b: usize| match b {
        0 => Pose::at(DVec3::new(-0.5, -4.0, 0.0)),
        1 => Pose::IDENTITY,
        _ => Pose::at(DVec3::new(0.5, -4.0, 0.0)),
    };
    let mut rope = Rope::new(&d, pose);
    let h = 1.0 / 240.0;
    for (s, t) in rope.segments.iter_mut().zip([1000.0, 3000.0]) {
        s.lambda = t * h;
        s.lambda_step = h;
    }
    rope.advance(pose);
    assert_eq!(rope.nodes.get(1).map(|n| n.slip), Some(1));
    for s in &mut rope.segments {
        s.lambda = 0.0;
    }
    if let Some(s) = rope.segments.get_mut(1) {
        s.slide = 1.0;
    }
    let frees: Vec<f64> = rope.segments.iter().map(|s| s.free).collect();
    rope.advance(pose);
    let now: Vec<f64> = rope.segments.iter().map(|s| s.free).collect();
    assert_eq!(now, frees);
    assert_eq!(rope.nodes.get(1).map(|n| n.slip), Some(0));
}

/// A drum winding in a span already 1 mm above its shortest. Review of round 7, finding 3: the drum takes only the
/// 1 mm the span gives up, so the rope on the drum plus the span's is kept (before, the drum gained the whole 10 mm
/// wound).
#[test]
fn a_drum_winding_a_short_span_takes_only_the_rope_it_has() {
    let drum = Drum {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(0.37),
        width: Meters::new(0.8),
        spooled: Meters::new(30.0),
        sense: Sense::Negative,
    };
    let d = desc(Anchor::Drum(drum), Vec::new(), DVec3::ZERO);
    let pose = |turn: f64| {
        move |b: usize| match b {
            0 => Pose::new(DVec3::ZERO, DQuat::from_rotation_z(turn)),
            _ => Pose::at(DVec3::new(20.0, 0.37, 0.0)),
        }
    };
    let mut rope = Rope::new(&d, pose(0.0));
    if let Some(s) = rope.segments.first_mut() {
        s.free = 2e-3;
    }
    let total = |r: &Rope<usize>| r.spooled() + r.segments.first().map_or(0.0, |s| s.free);
    let before = total(&rope);
    // A positive turn winds in: 10 mm at 0.37 m.
    rope.advance(pose(0.01 / 0.37));
    assert!((total(&rope) - before).abs() < 1e-12, "made {} m of rope", total(&rope) - before);
}

/// The round 9 review, finding 2: a span both its rims slip towards (tight to both) is tied in the solve to the
/// first rim only, and the second holds for that substep (`kn-constraint`, `block/tie.rs`). So only the first rim
/// moves rope: the slide the solve left on the shared span is the first rim's. The second read it too, and moved as
/// much again out of its own slack span, which the solve had held.
#[test]
fn a_span_tight_to_both_its_rims_takes_rope_over_the_first_only() {
    let bar = sheave(0.5, Grip::Slides { friction: 0.2 });
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, bar), (3, bar)], DVec3::ZERO);
    let pose = |b: usize| match b {
        0 => Pose::at(DVec3::new(-1.5, -4.0, 0.0)),
        1 => Pose::at(DVec3::new(-1.0, 0.0, 0.0)),
        3 => Pose::at(DVec3::new(1.0, 0.0, 0.0)),
        _ => Pose::at(DVec3::new(1.5, -4.0, 0.0)),
    };
    let mut rope = Rope::new(&d, pose);
    let h = 1.0 / 240.0;
    for (s, t) in rope.segments.iter_mut().zip([1000.0, 3000.0, 1000.0]) {
        s.lambda = t * h;
        s.lambda_step = h;
    }
    rope.advance(pose);
    assert_eq!(rope.nodes.iter().map(|n| n.slip).collect::<Vec<_>>(), vec![0, 1, -1, 0]);
    let frees: Vec<f64> = rope.segments.iter().map(|s| s.free).collect();
    if let Some(s) = rope.segments.get_mut(1) {
        s.slide = 0.002 / h;
    }
    rope.advance(pose);
    let moved = |i: usize| rope.segments.get(i).map_or(0.0, |s| s.free) - frees.get(i).copied().unwrap_or(0.0);
    assert!((moved(0) + 0.002).abs() < 1e-12, "the first rim's slack span moved {}", moved(0));
    assert!((moved(1) - 0.002).abs() < 1e-12, "the shared span gained {}", moved(1));
    assert!(moved(2).abs() < 1e-12, "the held rim's slack span moved {}", moved(2));
    assert_eq!(rope.nodes.get(2).map(|n| n.slip), Some(0), "the second rim still slips");
}

/// The round 9 review, finding 7: a rope laid straight over a bar, level over its top, wraps nothing however the
/// rig is turned, and with one whole turn besides wraps exactly one: its arrival and departure points coincide, and
/// the rounding of their angle, a hair below zero, read as a turn less a hair, `2π − ε`, latched for good.
#[test]
fn a_rope_grazing_a_bar_wraps_nothing_however_the_rig_is_turned() {
    for turns in [0, 1] {
        let bar = Sheave { turns, ..sheave(0.5, Grip::Slides { friction: 0.3 }) };
        let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, bar)], DVec3::ZERO);
        let mut worst: f64 = 0.0;
        for k in 0..400_u32 {
            let a = f64::from(k);
            let turn = DQuat::from_rotation_x(a * 0.7311)
                * DQuat::from_rotation_y(a * 1.3197)
                * DQuat::from_rotation_z(a * 0.4517);
            let pose = move |b: usize| match b {
                0 => Pose::new(turn * DVec3::new(-10.0, 0.5, 0.0), turn),
                1 => Pose::new(DVec3::ZERO, turn),
                _ => Pose::new(turn * DVec3::new(10.0, 0.5, 0.0), turn),
            };
            let rope = Rope::new(&d, pose);
            worst = worst.max((rope.wrap(1) - core::f64::consts::TAU * f64::from(turns)).abs());
        }
        assert!(worst < 1e-9, "with {turns} turns a grazing rope wraps up to {worst} rad off");
    }
}

/// The round 9 review, finding 8: rope arriving onto a rim from a span at its shortest takes only what that span
/// has, and the rim gains only that: the rope between the made-fast ends, the spans' free lengths and the arc on the
/// rim, stays what it was. The arc grew by the tangent point's whole move while the span gave a tenth of it.
#[test]
fn rope_arriving_onto_a_rim_from_a_short_span_is_not_made() {
    let bar = sheave(0.5, Grip::Turns);
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, bar)], DVec3::ZERO);
    let anchor = |turn: f64| DQuat::from_rotation_z(turn) * DVec3::new(-0.5, -4.0, 0.0);
    let pose = |turn: f64| {
        move |b: usize| match b {
            0 => Pose::at(anchor(turn)),
            1 => Pose::IDENTITY,
            _ => Pose::at(DVec3::new(0.5, -4.0, 0.0)),
        }
    };
    let mut rope = Rope::new(&d, pose(0.0));
    if let Some(s) = rope.segments.first_mut() {
        s.free = super::SHORTEST + 1e-4;
    }
    let total = |r: &Rope<usize>| r.segments.iter().map(|s| s.free).sum::<f64>() + 0.5 * r.wrap(1);
    let (before, wrapped) = (total(&rope), rope.wrap(1));
    rope.advance(pose(0.01));
    assert!(rope.wrap(1) > wrapped, "the arrival point moved off the rim, not onto it");
    assert!((total(&rope) - before).abs() < 1e-12, "made {} m of rope", total(&rope) - before);
}

/// A sheave that spins on with no rope left on the side it takes it from slides under its rope: 5 rad of 0.5 m, with 5 mm before it and a quarter turn on it, and the rope is
/// as long as it was (fuzz seed 1000004135).
#[test]
fn a_sheave_spun_past_the_rope_it_has_makes_none() {
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, sheave(0.5, Grip::Turns))], DVec3::ZERO);
    let pose = |turn: f64| {
        move |b: usize| match b {
            0 => Pose::at(DVec3::new(-0.005, 0.5, 0.0)),
            1 => Pose::new(DVec3::ZERO, DQuat::from_rotation_z(turn)),
            _ => Pose::at(DVec3::new(0.5, -3.0, 0.0)),
        }
    };
    let mut rope = Rope::new(&d, pose(0.0));
    let whole = rope.length();
    for k in 1..=50 {
        rope.advance(pose(-0.1 * f64::from(k)));
        assert!((rope.length() - whole).abs() < 1e-12, "{} m from nothing at step {k}", rope.length() - whole);
    }
    let after = rope.segments.get(1).map_or(0.0, |s| s.free);
    assert!(after > 3.7 && after <= whole, "all of it went over: {after} of {whole}");
}

/// The round 11 review, finding 3: a rim gives up only the rope it has. A rope laid level over a fixed sheave's top
/// wraps nothing; its end raised by steps lifts the departure point back past the arrival point, an arc below zero,
/// and the span after took rope for it every step, rope from nowhere, while the reported wrap stayed at zero. Raised,
/// the rope now leaves the sheave (`leave.rs`), its two spans one; lowered back to level it grazes the top, still off;
/// lowered under it, the sheave takes the rope back. None is made or lost either way.
#[test]
fn a_rim_with_no_arc_left_gives_no_rope() {
    let d = desc(Anchor::Point(DVec3::ZERO), vec![(1, sheave(0.5, Grip::Turns))], DVec3::ZERO);
    let pose = |up: f64| {
        move |b: usize| match b {
            0 => Pose::at(DVec3::new(-10.0, 0.5, 0.0)),
            1 => Pose::IDENTITY,
            _ => Pose::at(DVec3::new(10.0, 0.5 + up, 0.0)),
        }
    };
    let mut rope = Rope::new(&d, pose(0.0));
    let total = |r: &Rope<usize>| r.segments.iter().map(|s| s.free).sum::<f64>() + 0.5 * r.wrap(1);
    let before = total(&rope);
    let on = |r: &Rope<usize>| r.nodes.get(1).is_some_and(crate::Node::is_on);
    // Raised by steps, lowered back to level, then under it: none made either way.
    for k in (1..=20).chain((0..20).rev()).chain((1..=5).map(|k| -k)) {
        rope.advance(pose(0.01 * f64::from(k)));
        assert!((total(&rope) - before).abs() < 1e-12, "at {k}: made {} m of rope", total(&rope) - before);
        assert_eq!(on(&rope), k < 0, "at {k} the sheave is on the path: {}", on(&rope));
    }
}

/// The round 11 review, finding 2 (its second half): a rope held by its end on a drum, its hook moved from outside
/// (`Rope::forget`, as a teleport does), moves no rope: the move is not the drum turning. The clamp's last reading
/// was kept through `forget`, and the hook's jump read as the end swinging past where the rope leaves the rim, which
/// wound rope off the span onto the spool.
#[test]
fn a_clamped_rope_moved_from_outside_moves_no_rope() {
    let drum = Drum {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(0.37),
        width: Meters::new(0.8),
        spooled: Meters::new(0.1),
        sense: Sense::Negative,
    };
    let d = desc(Anchor::Drum(drum), Vec::new(), DVec3::ZERO);
    let pose = |turn: f64, end: DVec3| {
        move |b: usize| match b {
            0 => Pose::new(DVec3::ZERO, DQuat::from_rotation_z(turn)),
            _ => Pose::at(end),
        }
    };
    let far = DVec3::new(20.0, 0.37, 0.0);
    let mut rope = Rope::new(&d, pose(0.0, far));
    // Paid out past its last rope: 0.1 m, then 0.01 rad more.
    rope.advance(pose(-0.1 / 0.37 - 0.01, far));
    assert!(rope.clamp.is_some() && rope.spooled() == 0.0, "the drum did not run out");
    let frees: Vec<f64> = rope.segments.iter().map(|s| s.free).collect();
    rope.forget();
    rope.advance(pose(-0.1 / 0.37 - 0.01, DVec3::new(15.0, -12.0, 0.0)));
    assert_eq!(rope.spooled(), 0.0, "rope was wound onto the drum by a move from outside");
    for (s, f) in rope.segments.iter().zip(&frees) {
        assert!((s.free - f).abs() < 1e-12, "a span went from {f} to {} m", s.free);
    }
}

/// A rope drawn from a point down one side of a sheave of 0.5 m, half round under it and up the other side: its line goes
/// round the rim, never across it, and is as long as the two spans and the half turn.
#[test]
fn a_ropes_line_goes_round_its_sheave() {
    let rim = Sheave { sense: Sense::Positive, ..sheave(0.5, Grip::Turns) };
    let d = desc(Anchor::Point(DVec3::new(-0.5, 3.0, 0.0)), vec![(1, rim)], DVec3::new(0.5, 3.0, 0.0));
    let still = |_| Pose::at(DVec3::ZERO);
    let line = Rope::new(&d, still).curve(still);
    let long: f64 = line.array_windows().map(|[a, b]| (b - a).length()).sum();
    assert!((long - (6.0 + 0.5 * core::f64::consts::PI)).abs() < 0.01, "{long}: {line:?}");
    assert!(line.iter().all(|p| p.length() > 0.499), "{line:?}");
    assert!(line.iter().any(|p| (p - DVec3::new(0.0, -0.5, 0.0)).length() < 0.07), "{line:?}");
}
