//! The parametric gait's numbers, the footfall plan over stairs and steps (PER-05's envelope), and the swing's
//! clearance.

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond};

use super::plan::{self, Envelope, Sole, Step};
use super::{Cadence, SwingPath};

/// The reference person's boot: 5.5 cm of heel behind the ankle, 22 cm of toe ahead, the ankle 6.8 cm up.
const SOLE: Sole = Sole { heel: Meters::new(0.055), toe: Meters::new(0.22), ankle: Meters::new(0.068) };

/// At 1.3 m/s a 1.755 m adult takes about 110 steps a minute of about 0.71 m (Perry & Burnfield 2010's free walk:
/// 113 steps a minute, 0.71 m), each step 0.55 s with 0.44 s in the air; the walking limit is near 2.1 m/s.
#[test]
fn free_walk_cadence() {
    let c = Cadence::at(MetersPerSecond::new(1.3), Meters::new(1.755));
    let per_minute = 60.0 / c.time.value();
    eprintln!("1.3 m/s: {per_minute:.1} steps/min, {:.3} m, swing {:.3} s", c.length.value(), c.swing.value());
    assert!((per_minute - 110.3).abs() < 1.0, "{per_minute}");
    assert!((c.length.value() - 0.706).abs() < 0.01);
    assert!((c.length.value() * per_minute / 60.0 - 1.3).abs() < 1e-9);
    assert!((c.swing.value() + c.double.value() - c.time.value()).abs() < 1e-12);
    let fastest = Cadence::fastest(Meters::new(1.755)).value();
    assert!((fastest - 2.14).abs() < 0.02, "{fastest}");
}

/// A flight of stairs of `rise` and `tread`, its first riser at `x0`, `steps` of them, then a landing.
fn stairs(x0: f64, rise: f64, tread: f64, steps: u32) -> impl Fn(f64, f64) -> f64 {
    move |x: f64, _z: f64| {
        if x < x0 {
            return 0.0;
        }
        let k = ((x - x0) / tread).floor() + 1.0;
        rise * k.min(f64::from(steps))
    }
}

/// Walks the planner up (or down) a ground: each footfall from the other foot's, alternating sides.
fn climb(ground: &impl Fn(f64, f64) -> f64, from: DVec3, steps: u32) -> Vec<Step> {
    let mut feet = [DVec3::new(from.x, from.y, -0.09), DVec3::new(from.x, from.y, 0.09)];
    let mut out = Vec::new();
    for k in 0..steps {
        let (stance, swing) = if k % 2 == 0 { (0, 1) } else { (1, 0) };
        let aside = DVec3::new(0.0, 0.0, feet[swing].z - feet[stance].z);
        let step = plan::next(feet[stance], aside, DVec3::X, Meters::new(0.7), &SOLE, &Envelope::PERSON, ground);
        let Step::Walk(f) = step else {
            out.push(step);
            break;
        };
        feet[swing] = f.at;
        out.push(step);
    }
    out
}

/// A slow step made longer keeps its pace and its swing, and one long enough stays as it is.
#[test]
fn a_long_step_keeps_the_pace() {
    let least = Meters::new(0.5);
    let slow = Cadence::at(MetersPerSecond::new(0.3), Meters::new(1.755));
    let long = slow.striding(least);
    assert!(long.length == least && long.speed == slow.speed && long.swing == slow.swing);
    assert!(
        (long.time.value() - 0.5 / 0.3).abs() < 1e-12 && (long.swing + long.double - long.time).value().abs() < 1e-12
    );
    let brisk = Cadence::at(MetersPerSecond::new(1.3), Meters::new(1.755));
    assert_eq!(brisk.striding(least), brisk);
}

/// PER-05: standard 180 mm stairs (280 mm treads) are walked one tread a step, every ankle over its tread and no sole
/// into a higher one; a
/// 380 mm truck step is walked; a 480 mm block is refused for walking (a mantle), the boundary exact at 400 mm.
#[test]
fn per05_step_envelope() {
    let flight = stairs(0.30, 0.18, 0.28, 6);
    let steps = climb(&flight, DVec3::ZERO, 10);
    let mut level = 0.0;
    for s in &steps {
        let Step::Walk(f) = s else { panic!("{s:?}") };
        let (hi, _) = plan::under(f.at, DVec3::X, &SOLE, &flight);
        assert!((hi - f.at.y).abs() < 1e-12, "sole into a higher level at {:?}", f.at);
        assert!((flight(f.at.x, 0.0) - f.at.y).abs() < 1e-12, "ankle off its tread at {:?}", f.at);
        assert!(f.rise.value() <= 0.18 + 1e-9);
        level = f.at.y;
    }
    assert!((level - 6.0 * 0.18).abs() < 1e-9, "{level}");
    for (rise, walked) in [(0.38, true), (0.400, true), (0.401, false), (0.48, false)] {
        let block = move |x: f64, _z: f64| if x >= 0.35 { rise } else { 0.0 };
        let next = plan::next(
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 0.18),
            DVec3::X,
            Meters::new(0.7),
            &SOLE,
            &Envelope::PERSON,
            &block,
        );
        eprintln!("{rise} m: {next:?}");
        match next {
            Step::Walk(f) => assert!(walked && (f.rise.value() - rise).abs() < 1e-12),
            Step::Mantle(f) => assert!(!walked && (f.rise.value() - rise).abs() < 1e-12),
            other => panic!("{other:?}"),
        }
    }
    // Down the same flight: one tread a step, and a 0.6 m drop is not a step.
    let top = 6.0 * 0.18;
    let down = move |x: f64, z: f64| top - flight(-x + 2.0, z);
    let steps = climb(&down, DVec3::ZERO, 10);
    assert!(steps.iter().all(|s| matches!(s, Step::Walk(f) if f.rise.value() >= -0.18 - 1e-9)), "{steps:?}");
    let ledge = |x: f64, _z: f64| if x >= 0.3 { -0.6 } else { 0.0 };
    let next = plan::next(
        DVec3::ZERO,
        DVec3::new(0.0, 0.0, 0.18),
        DVec3::X,
        Meters::new(0.7),
        &SOLE,
        &Envelope::PERSON,
        &ledge,
    );
    assert!(matches!(next, Step::Drop(_)), "{next:?}");
}

/// The swing over a stair's nose never dips into it, and clears the ground by 6 cm at the three probes.
#[test]
fn swing_clears_the_nose() {
    let flight = stairs(0.30, 0.18, 0.30, 6);
    let ankle = SOLE.ankle.value();
    let from = DVec3::new(-0.35, ankle, 0.09);
    let to = DVec3::new(0.37, 0.18 + ankle, 0.09);
    let path = SwingPath::over(from, to, DVec3::X, &SOLE, &flight);
    let mut least = f64::INFINITY;
    for k in 0..=200 {
        let p = path.at(f64::from(k) / 200.0);
        let (hi, _) = plan::under(p, DVec3::X, &SOLE, &flight);
        least = least.min(p.y - ankle - hi);
    }
    let probes = [0.25, 0.5, 0.75].map(|s| {
        let p = path.at(s);
        p.y - ankle - plan::under(p, DVec3::X, &SOLE, &flight).0
    });
    eprintln!("apex {:.3} m, least clearance {:.3} m, at the probes {probes:.3?}", path.apex, least);
    // Never into the ground (it touches at lift-off and at the footfall), and 6 cm clear at the probes.
    assert!(least > -1e-9, "{least}");
    assert!(probes.iter().all(|c| *c >= super::swing::CLEARANCE - 1e-9), "{probes:?}");
    assert!((path.at(0.0) - from).length() < 1e-12 && (path.at(1.0) - to).length() < 1e-12);
}

/// A swing up a 380 mm step finds the riser's nose, asks a foot reaching it to stand over its level until the heel
/// is past it, and counts the foot over the level only then; a level swing has no nose.
#[test]
fn swing_finds_a_step_up_nose() {
    let step = |x: f64, _z: f64| if x >= 0.30 { 0.38 } else { 0.0 };
    let ankle = SOLE.ankle.value();
    let path =
        SwingPath::over(DVec3::new(-0.2, ankle, 0.0), DVec3::new(0.6, 0.38 + ankle, 0.0), DVec3::X, &SOLE, &step);
    let (at, level, face) = path.nose.expect("a nose");
    assert!((face - 0.38).abs() < 1e-12 && path.high(), "{face}");
    assert!((at.x - 0.30).abs() <= 0.011 && (level - 0.38).abs() < 1e-12, "{at:?} {level}");
    // Toe short of the nose by more than the margin: free; reaching it: held over the level; heel past: free again.
    let toe = SOLE.toe.value();
    let heel = SOLE.heel.value();
    assert!(path.over_nose(DVec3::new(0.30 - toe - 0.06, ankle, 0.0), &SOLE, 0.03).is_none());
    let held = path.over_nose(DVec3::new(0.30 - toe - 0.02, ankle, 0.0), &SOLE, 0.03).expect("held");
    assert!((held - (0.38 + ankle + 0.03)).abs() < 1e-12, "{held}");
    assert!(!path.past_nose(DVec3::new(0.30, 0.38 + ankle, 0.0), &SOLE));
    assert!(path.past_nose(DVec3::new(0.32 + heel, 0.38 + ankle, 0.0), &SOLE));
    assert!(path.over_nose(DVec3::new(0.32 + heel, 0.38 + ankle, 0.0), &SOLE, 0.03).is_none());
    let flat = |_x: f64, _z: f64| 0.0;
    let level = SwingPath::over(DVec3::new(-0.2, ankle, 0.0), DVec3::new(0.6, ankle, 0.0), DVec3::X, &SOLE, &flat);
    assert!(level.nose.is_none() && level.past_nose(DVec3::ZERO, &SOLE));
    // The level swing keeps its cadence's time; the step up's foot rises 0.44 m or more, so it takes longer.
    assert!((level.time(0.44) - 0.44).abs() < 1e-12);
    let rise = path.apex - path.from.y;
    assert!(rise > 0.44 && (path.time(0.44) - 2.0 * rise / super::swing::RISE_SPEED).abs() < 1e-12, "{rise}");
    // Up a 10° slope there is no face, so no nose.
    let slope = |x: f64, _z: f64| 0.176 * x;
    let up = SwingPath::over(DVec3::new(0.0, ankle, 0.0), DVec3::new(0.6, 0.106 + ankle, 0.0), DVec3::X, &SOLE, &slope);
    assert!(up.nose.is_none());
    // A 180 mm stair's riser is no high step: its swing keeps the cadence's time.
    let stair = |x: f64, _z: f64| if x >= 0.30 { 0.18 } else { 0.0 };
    let tread =
        SwingPath::over(DVec3::new(-0.2, ankle, 0.0), DVec3::new(0.5, 0.18 + ankle, 0.0), DVec3::X, &SOLE, &stair);
    assert!(tread.nose.is_some() && !tread.high() && (tread.time(0.44) - 0.44).abs() < 1e-12);
}

/// Down a stair the foot goes to the edge first when that is farther than its toe, then onto the tread, whose begin, end
/// and level above the swing knows (`docs/decisions.md` §801); down a slope it knows none.
#[test]
fn swing_finds_a_tread_down() {
    let ground = |x: f64, _: f64| -0.17 * (((x - 1.0) / 0.29).floor() + 1.0).clamp(0.0, 4.0);
    let aside = DVec3::new(0.0, 0.0, 0.18);
    let next = |x: f64| {
        plan::next(DVec3::new(x, 0.0, 0.0), aside, DVec3::X, Meters::new(0.7), &SOLE, &Envelope::PERSON, &ground)
    };
    let Step::Walk(edge) = next(0.4) else { panic!("walks") };
    assert!(edge.rise.value() == 0.0 && edge.at.x + SOLE.toe.value() < 1.0 && edge.at.x > 0.7, "{edge:?}");
    let Step::Walk(down) = next(edge.at.x) else { panic!("walks") };
    assert!((down.rise.value() + 0.17).abs() < 1e-9, "{down:?}");
    let up = DVec3::Y * SOLE.ankle.value();
    let path = SwingPath::over(edge.at.with_z(0.18) + up, down.at + up, DVec3::X, &SOLE, &ground);
    let tread = path.tread.expect("a tread");
    assert!((tread.begins.x - 1.0).abs() < 0.02 && (tread.ends.x - 1.29).abs() < 0.02, "{tread:?}");
    assert_eq!(tread.above, 0.0);
    let short = DVec3::new(1.0, 0.1, 0.18);
    assert!(path.over_nose(short, &SOLE, 0.04).is_some_and(|y| (y - 0.108).abs() < 1e-9));
    assert!(path.over_nose(DVec3::new(1.07, 0.1, 0.18), &SOLE, 0.04).is_none());
    let slope = |x: f64, _: f64| -0.2 * x;
    let path = SwingPath::over(up, DVec3::new(0.6, -0.12, 0.0) + up, DVec3::X, &SOLE, &slope);
    assert_eq!(path.tread, None);
}
