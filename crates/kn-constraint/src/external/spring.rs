//! A compliant row's spring over a substep (`external.rs`): the force it is taken to push with, how much of the rates its
//! damper reads, and what is done where it is too stiff for the substep to follow ([`STIFF`]; decisions §865).

use super::At;
use crate::block::Terms;
use crate::rows::Kind;
use kn_articulation::ExternalKind;

/// The force a compliant row's spring pushed with over the substep, as the biased pass's impulse `lambda` has it at the true
/// rate `rate` it left: its whole force less its damper's.
///
/// The spring's place at the substep's end gives the same force, but only as nearly as the bodies went where the pass took them.
/// A stop a step meets a hundred times over turns a tenth of a millimetre there into thousands of newtons, and read so it
/// threw a 2.5 kg block off at 109 m/s that had met it at 10 (decisions §865).
pub(super) fn spring_force(kind: ExternalKind, at: &At, lambda: f64, h: f64, (rate, end): (f64, f64)) -> Option<f64> {
    let ExternalKind::Compliant { stiffness, damping, least, most, .. } = kind else { return None };
    // What it would have were it solved again from where the pass left its row.
    let stands = pulls_at(kind, at.mean, at.start, end);
    if h * h * stiffness * at.gives <= STIFF {
        return Some(stands);
    }
    let force = if at.whole { lambda / h } else { 2.0 * lambda / h - at.held };
    if force <= least || force >= most {
        // Its bound, or nothing: the spring asks for as much or more.
        return Some(stands);
    }
    let (of_mean, of_start) =
        if at.whole || at.mean { (1.0, 0.0) } else { damped_at((stiffness, damping), at.gives, h) };
    let solved = force + damping * (of_mean * rate + of_start * at.was);
    // Where the solve went on to leave the row at another rate than the one its impulse was found for (its block's
    // contacts swept after it, another block on its tree), what it would have were it solved again from there.
    Some(solved + (stands - solved) * takes(kind, at.gives, h))
}

/// `(ω h)²` of a spring past which it is too stiff for the substep to follow: 5 radians a substep. From 2 on it turns the
/// rate it meets round within the substep (`u₁ = u₀ (1 − w / 2) / (1 + w / 2)`, `w = (ω h)²`), at 25 to −0.85 of it. A
/// softer one is met by its own law alone, as it was before the stiff ones' mends (decisions §865).
pub(crate) const STIFF: f64 = 25.0;

/// Whether a row is a spring's too stiff for a substep `h` to follow ([`STIFF`]).
pub(crate) fn is_stiff(kind: &Kind, h: f64) -> bool {
    is_past(kind, h, STIFF)
}

/// Whether a row is a spring's whose `(ω h)²` is past `most`.
pub(crate) fn is_past(kind: &Kind, h: f64, most: f64) -> bool {
    match *kind {
        Kind::External { kind: ExternalKind::Compliant { stiffness, .. }, gives, .. } => {
            h * h * stiffness * gives > most
        }
        _ => false,
    }
}

/// How strong a damper may be for the bound that keeps it from giving energy, as `z² / w`, four times the square of its
/// share of critical: five times critical. Stronger ones are a limb's or a foot's, whose row is judged by its light side
/// alone: a standing person's ankles have `z = 578` and `w = 8` by their feet, which the ground holds, and people fell on
/// uneven ground and off high steps with it (decisions §1301).
const HEAVY: f64 = 100.0;

/// How much of the mean rate and of the start's a damper `c` beside a spring `k` reads while the positions are moved: `2` and
/// `−1`, the rate the substep ends with, where the substep follows the spring, and `1` and `0`, the mean, where it does
/// not. Of the end's rate the share `q = min(1, 25 / w, 2 / z + 4 / w)`, `w = (ω h)²` and `z = c h a`, and of the mean the
/// rest.
///
/// By `w / (1 + w)`, which reads some of the mean on every spring, a walker's knees and hips were damped otherwise than their
/// own law asks, and people fell on a truck bed that they had kept their feet on (decisions §865). The last bound is where the
/// two begin to give energy: a spring turns the rate round within the substep from `w = 2` on, and a damper that reads the rate
/// left, `u₁`, then pushes the way the row went, `u`. A row met at its rest by both on a lone body does no work on it as
/// long as `½ w u + z (q u₁ + (1 − q) u) ≥ 0`, which is `q ≤ 2 / z + 4 / w`. A 24 kg slide on a spring of 4.6 radians a
/// step and a damper of `z = 7.7` came out of one step with 1.9 times the energy it had had there (decisions §1301).
pub(super) fn damped_at((k, c): (f64, f64), gives: f64, h: f64) -> (f64, f64) {
    let a = kn_math::det::max(gives, 0.0);
    let (w, z) = (h * h * k * a, h * c * a);
    let follows = if w > STIFF { STIFF / w } else { 1.0 };
    let q = if z * z < HEAVY * w && w * z > 2.0 * w + 4.0 * z {
        kn_math::det::min(follows, 2.0 / z + 4.0 / w)
    } else {
        follows
    };
    (1.0 + q, -q)
}

/// What a compliant row's spring pushes with, having stood at `start` as the substep began and at `end` now.
fn pulls_at(kind: ExternalKind, mean: bool, start: f64, end: f64) -> f64 {
    let ExternalKind::Compliant { stiffness: k, least, most, .. } = kind else { return 0.0 };
    if mean { path_mean((-k * start, -k * end), (least, most)).0 } else { -k * end }
}

/// A compliant row's spring's force, `force`, where the projection moved its end on from `was` to `now`.
pub(super) fn moved_on(
    force: f64,
    kind: ExternalKind,
    (mean, gives, h): (bool, f64, f64),
    start: f64,
    (was, now): (f64, f64),
) -> f64 {
    let there = pulls_at(kind, mean, start, now);
    let share = takes(kind, gives, h);
    if share >= 1.0 { there } else { force + (there - pulls_at(kind, mean, start, was)) * share }
}

/// `(ω h)²` of a spring whose force is its mean, past which [`ringing`] stills it, the more the further: 20 radians a
/// substep. Undamped, its rate turned round whole every substep, and grew where a turning tree's inertia fed it. One that
/// the substep follows keeps its energy whole.
const FAR_BEYOND: f64 = 400.0;

/// The damper that stills a spring too stiff for the substep to follow, `(h k / 8)(1 − 25 / w)`, `w = (ω h)² = h² k a`,
/// for one past 5 radians a substep.
///
/// Newmark's `β = 1/2`, `γ = 1` turns such a spring's rate round every substep and hardly shrinks it, its eigenvalue
/// nearing −1 as `ω h` grows (−0.67 at 5 radians, −0.92 at 10; `x₁ → 0`, `u₁ → −u₀ − 2 x₀ / h`), so whatever a turning
/// tree's inertia fed it grew: a 40 kg arm held by springs of 480 and 970 radians a substep gained a fifth of its energy
/// in fifty steps, half as much again each step (decisions §865). With this one the rate left is `1 / (1 + (ω h)² / 8)`
/// of that.
///
/// It acts only where the rate has turned round within the substep, or the force of a spring that is read at its mean
/// has: on a drawgear's shank that lets its force down in one stiff substep it was 1 % of what the gear closes. On the
/// softer springs a crawler's shoes press the ground with, it came and went with their last trembling and shook their grip
/// by a quarter of a per cent.
pub(super) fn ringing(stiffness: f64, gives: f64, h: f64) -> f64 {
    let w = h * h * stiffness * kn_math::det::max(gives, 0.0);
    if w > STIFF { 0.125 * h * stiffness * (1.0 - STIFF / w) } else { 0.0 }
}

/// The free motion's curvature along a row as a rate, `curve / h`, as far as it can be one that comes back each substep, whose
/// opposite a row at rest under it keeps: no more than the rate the row had, and a hundredth of a radian or a metre a substep.
/// Held forces that fling a light arm between two hard springs bend its free motion by a fifth of a radian once, and what
/// stills the springs' ringing took that for the rate to leave it at: 47 rad/s, with a third of a ton on it (decisions §1469).
pub(super) fn steady(at: &At, h: f64) -> f64 {
    let bends = at.curve / h;
    let had = at.was - 2.0 * bends;
    let most = had.abs() + BENDS / h;
    kn_math::det::clamp(bends, -most, most)
}

/// How far a free motion may bend in a substep whatever its row's rate, rad or m ([`steady`]).
const BENDS: f64 = 0.01;

/// The share of what the projection moved it by ([`moved_on`]) that a compliant row on sides that `gives` takes up within
/// the substep, `1 / (1 + ½ (h² k a − 25))`, all of it up to `h² k a = 25` ([`STIFF`]) and past it near
/// `1 / (1 + ½ h² k a)`, what it would have were its joint solved again from where the projection left it. The rest is its
/// next substep's, from its new place. The gears of one branch of a tree, projected, turned another branch's joint by half
/// a milliradian, and a spring there that beat at 800 radians a step answered that alone with 540 times its force
/// (decisions §865).
fn takes(kind: ExternalKind, gives: f64, h: f64) -> f64 {
    let ExternalKind::Compliant { stiffness, .. } = kind else { return 1.0 };
    let past = h * h * stiffness * kn_math::det::max(gives, 0.0) - STIFF;
    1.0 / (1.0 + 0.5 * kn_math::det::max(past, 0.0))
}

/// A compliant row's terms where its force is the mean over the substep, so its spring takes no energy from what it
/// moves and gives it none: `λ = h (F̄ − c u)`, `F̄` its force `F(C) = −k C` within its bounds averaged over the path from
/// `C₀` to `C₁ = C₀ + h u`, the discrete gradient of its energy, `F̄ (C₁ − C₀) = V(C₀) − V(C₁)` (Gonzalez, "Time
/// integration and discrete Hamiltonian systems", *Journal of Nonlinear Science* 6, 1996). On a spring that stays
/// within its bounds it is the mean of its ends' forces, Newmark's average acceleration (`β = 1/4`, `γ = 1/2`; Hughes,
/// *The Finite Element Method*, 1987, §9.1); on one that comes free within the substep, the mean of the ends' would
/// push it off with up to its force's half over the whole of it, and gain.
///
/// The biased pass moves the positions with half the impulse as before, `F̄` taken linear about the rate `rate` it stands
/// at; the relaxing pass gives the rest over the path the move took.
pub(super) fn averaged((k, c): (f64, f64), (least, most): (f64, f64), at: &At, h: f64, (v, rate): (f64, f64)) -> Terms {
    if let Some(force) = at.spring {
        let force = kn_math::det::clamp(force, least, most);
        // A spring that pulls and pushes is stilled where it beats far faster than the substep, as one read at its end
        // is (`ringing`); a stop keeps its bounce, which is what a mean force is asked for.
        let w = h * h * k * kn_math::det::max(at.gives, 0.0);
        let both = least < 0.0 && most > 0.0;
        let rings =
            if both && at.turns && w > FAR_BEYOND { ringing(k, at.gives, h) * (1.0 - FAR_BEYOND / w) } else { 0.0 };
        // Its damper at the mean of the rates it had and leaves, the nearer to the one it leaves the stronger it is
        // ([`ends`]), or on sides that move by their end rates, at that.
        let end = if at.whole { 1.0 } else { ends(h * c * kn_math::det::max(at.gives, 0.0)) };
        let damps = end * c;
        let push = force - (1.0 - end) * c * at.was - rings * steady(at, h);
        let damps = damps + rings;
        if damps > 0.0 {
            return Terms { r: v - push / damps, lo: h * least, hi: h * most, soft: 1.0 / (h * damps) };
        }
        return Terms { r: v, lo: h * force, hi: h * force, soft: 0.0 };
    }
    let (force, share) = path_mean((-k * at.start, -k * (at.start + h * rate)), (least, most));
    let s = h * k * share + c;
    // The whole substep's impulse on sides that move by their end rates, whose mean rate that is; else half.
    let (part, held) = if at.whole { (h, 0.0) } else { (0.5 * h, at.held) };
    if s <= 0.0 {
        return Terms { r: rate, lo: part * (force + held), hi: part * (force + held), soft: 0.0 };
    }
    Terms {
        r: (c * rate - force - held) / s,
        lo: part * (least + held),
        hi: part * (most + held),
        soft: 1.0 / (part * s),
    }
}

/// How much of the rate a damper leaves it reads, the rest being the one it met, where its row's force is a mean: the half,
/// a trapezoid's, up to `z = h c a = 2`, and from there on `1 - 1 / z`, by which it stops what it met and no more.
///
/// At the half, a damper of `z = 190` turned round the rate it met, and in one substep in which a gear had taken up all but
/// half a percent of that rate, it pushed for all of it still: a stop of 1.8e7 N·s/m, clear of its joint by 6 cm, gave the
/// two slides of a gear twice the energy they had (decisions §1224).
fn ends(z: f64) -> f64 {
    if z > 2.0 { 1.0 - 1.0 / z } else { 0.5 }
}

/// The mean of a force held within `least` and `most` as its unheld value goes evenly from `a` to `b`, and that mean's
/// rate of change with `b`.
fn path_mean((a, b): (f64, f64), (least, most): (f64, f64)) -> (f64, f64) {
    let held = |f: f64| kn_math::det::clamp(f, least, most);
    let (low, high) = if a <= b { (a, b) } else { (b, a) };
    let span = high - low;
    if span <= f64::EPSILON * (a.abs() + b.abs()) {
        let inside = least < a && a < most;
        return (held(a), if inside { 0.5 } else { 0.0 });
    }
    let (from, to) = (held(low), held(high));
    let mut sum = 0.5 * (from + to) * (kn_math::det::clamp(to, low, high) - kn_math::det::clamp(from, low, high));
    if from > low {
        sum += least * (kn_math::det::clamp(least, low, high) - low);
    }
    if to < high {
        sum += most * (high - kn_math::det::clamp(most, low, high));
    }
    let mean = sum / span;
    (mean, kn_math::det::clamp((held(b) - mean) / (b - a), 0.0, 1.0))
}
