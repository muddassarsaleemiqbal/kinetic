//! PER-09's limb half: random reachable targets solved exactly inside the ranges.

use kn_math::{DQuat, DVec3, noise};
use kn_person_body::skeleton::Side;
use kn_person_body::{Build, Layout};
use kn_units::Radians;

use super::{Angles, Limb, Refusal, Target};

/// A uniform number in `[lo, hi]` from the counter noise.
fn draw(seed: u64, i: u64, channel: u64, lo: f64, hi: f64) -> f64 {
    lo + (hi - lo) * noise::uniform(seed, i, 0, channel)
}

/// Angles drawn inside `range`, `margin` rad in from each end.
fn angles(seed: u64, i: u64, range: &kn_person_body::limits::Range, margin: f64) -> Angles {
    let pick = |r: [Radians; 2], c: u64| {
        let (lo, hi) = (r[0].value() + margin, r[1].value() - margin);
        Radians::new(if hi > lo { draw(seed, i, c, lo, hi) } else { 0.5 * (r[0].value() + r[1].value()) })
    };
    // The decomposition's middle angle stays inside ±90°.
    let abd = pick(range.abduction, 1);
    let abd = Radians::new(abd.value().clamp(-1.5, 1.5));
    Angles { flexion: pick(range.flexion, 0), abduction: abd, twist: pick(range.twist, 2) }
}

/// What a run of random targets came to.
struct Run {
    solved: u32,
    worst_tip: f64,
    worst_turn: f64,
    worst_excess: f64,
    nan: u32,
    nanos: f64,
}

/// Draws `count` reachable targets for `limb` on `side` by the forward kinematics of angles inside the ranges
/// (5° in, so the generating swivel is not alone), solves each and checks it.
fn run(limb: &Limb, side: Side, seed: u64, count: u32) -> Run {
    let margin = 5.0_f64.to_radians();
    let mut targets = Vec::new();
    let mut i = 0_u64;
    while targets.len() < usize::try_from(count).unwrap_or(0) {
        i += 1;
        let root = angles(seed, i, &limb.root, margin);
        let end = angles(seed ^ 0x5a5a, i, &limb.end, margin);
        let middle = Radians::new(draw(seed, i, 9, limb.middle[0].value() + margin, limb.middle[1].value() - margin));
        let t = limb.forward(side, &root, middle, &end);
        let wrist = t.tip - t.rotation * mirrored(limb.tip, side);
        let d = wrist.length();
        if d <= limb.reach() && d >= limb.fold() {
            targets.push(t);
        }
    }
    // The quickest of three passes, so a busy machine does not count against the solver.
    let mut nanos = f64::INFINITY;
    let mut solved = Vec::new();
    for _ in 0..3 {
        let start = std::time::Instant::now();
        solved = targets.iter().map(|t| limb.solve(side, t)).collect();
        nanos = nanos.min(start.elapsed().as_secs_f64() * 1e9 / f64::from(count));
    }
    let mut out = Run { solved: 0, worst_tip: 0.0, worst_turn: 0.0, worst_excess: f64::NEG_INFINITY, nan: 0, nanos };
    for (t, s) in targets.iter().zip(solved) {
        let Ok(p) = s else { continue };
        out.solved += 1;
        let back = limb.forward(side, &p.root, p.middle, &p.end);
        let all =
            [p.root.flexion, p.root.abduction, p.root.twist, p.middle, p.end.flexion, p.end.abduction, p.end.twist];
        if all.iter().any(|a| !a.value().is_finite()) || !back.tip.is_finite() {
            out.nan += 1;
        }
        out.worst_tip = out.worst_tip.max((back.tip - t.tip).length());
        out.worst_turn = out.worst_turn.max(back.rotation.angle_between(t.rotation));
        let excess =
            p.root.excess(&limb.root).max(p.end.excess(&limb.end)).max(p.middle.value() - limb.middle[1].value());
        out.worst_excess = out.worst_excess.max(excess);
    }
    out
}

fn mirrored(p: DVec3, side: Side) -> DVec3 {
    match side {
        Side::Right => p,
        Side::Left => super::mirror_point(p),
    }
}

fn check(name: &str, r: &Run, count: u32) {
    eprintln!(
        "{name}: {}/{count} solved, tip {:.2e} m, turn {:.2e} rad, excess {:.2e} rad, NaN {}, {:.0} ns a solve",
        r.solved, r.worst_tip, r.worst_turn, r.worst_excess, r.nan, r.nanos
    );
    assert_eq!(r.solved, count);
    assert_eq!(r.nan, 0);
    assert!(r.worst_tip < 1e-3, "{}", r.worst_tip);
    assert!(r.worst_turn < 1e-6, "{}", r.worst_turn);
    assert!(r.worst_excess <= 1e-9, "{}", r.worst_excess);
    // Timed only in an optimised build; a debug build is several times slower. The 2 µs budget is held by the speed
    // phase's own runs on the gate machine (§471); here a ten-times margin catches only a solver gone wrong, since a
    // shared machine under load measured 1.8–2.2 µs.
    if !cfg!(debug_assertions) {
        assert!(r.nanos < 20_000.0, "{} ns", r.nanos);
    }
}

/// PER-09: 1,000 random reachable targets for each arm and each leg (near full extension and folded included, the
/// seated reach the same limb in the torso's frame) are met within 1 mm, with no NaN and no joint outside its range,
/// in under 2 µs a solve (that budget checked in the speed phase, §471; here within ten times it).
#[test]
fn per09_limbs_exact_inside_ranges() {
    let layout = Layout::standing(Build::REFERENCE);
    for (name, limb) in [("arm", Limb::arm(&layout)), ("leg", Limb::leg(&layout))] {
        for (side, seed) in [(Side::Right, 11), (Side::Left, 12)] {
            let r = run(&limb, side, seed, 1000);
            check(&format!("{name} {side:?}"), &r, 1000);
        }
    }
}

/// A target 1.5 m from the shoulder is refused as out of reach, cleanly.
#[test]
fn out_of_reach_is_refused() {
    let arm = Limb::arm(&Layout::standing(Build::REFERENCE));
    let far = Target { tip: DVec3::new(1.5, 0.0, 0.0), rotation: DQuat::IDENTITY };
    assert!(matches!(arm.solve(Side::Right, &far), Err(Refusal::OutOfReach { .. })));
    let near = Target { tip: arm.tip, rotation: DQuat::IDENTITY };
    assert!(matches!(arm.solve(Side::Right, &near), Err(Refusal::TooNear { .. })));
}

/// Reaching straight ahead at shoulder height, the right arm's elbow lies below the line and out, the comfortable
/// swivel, and the left arm is its mirror image.
#[test]
fn reach_ahead_is_comfortable_and_mirrored() {
    let arm = Limb::arm(&Layout::standing(Build::REFERENCE));
    let rotation = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let ahead = Target { tip: DVec3::new(0.55, 0.0, 0.0), rotation };
    let right = arm.solve(Side::Right, &ahead).expect("right");
    assert!(right.middle_point.y < 0.0 && right.middle_point.z > 0.0, "{:?}", right.middle_point);
    let left = arm.solve(Side::Left, &ahead).expect("left");
    assert!((left.middle_point - super::mirror_point(right.middle_point)).length() < 1e-12);
    assert_eq!(left.root, right.root);
}
