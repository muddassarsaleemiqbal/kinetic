//! A rim leaving the rope's path and taking it back, in the machine solver.

use kn_math::DVec3;

use crate::tests::body;
use crate::{Model, RopeDesc, RopeNode, RopePlace, Settings, Solver};

/// The hook's mass, kg, and the rope's `E A`, N (a 40 mm wire rope's, as `kn-rope`'s tests).
const KG: f64 = 50.0;
const EA: f64 = 7.3e7;

/// The fast end, the sheave's centre and radius (as the world's rig, `kn-physics`'s `rope_limits.rs`).
const FAST: DVec3 = DVec3::new(-10.0, 0.5, 0.0);
const RADIUS: f64 = 0.5;

/// The world's rig: a 50 kg hook at `hook`, moving at `velocity`, on a rope made fast 10 m to the left of a fixed 0.5 m
/// sheave, level with its top, over the sheave (or past it, `off`) to the hook, laid at the hook's weight.
fn rig(hook: DVec3, velocity: DVec3, off: bool) -> Solver {
    let mut m = Model::default();
    m.bodies.push(body(1.0, FAST, true));
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    let mut b = body(KG, hook, false);
    b.velocity = velocity;
    m.bodies.push(b);
    let strain = KG * 9.806_65 / EA;
    let rim = RopePlace::Rim { centre: DVec3::ZERO, axis: DVec3::Z, radius: RADIUS, slip_friction: None, sense: -1.0 };
    let ends = if off {
        vec![(FAST, hook)]
    } else {
        vec![(FAST, DVec3::new(0.0, RADIUS, 0.0)), (DVec3::new(RADIUS, 0.0, 0.0), hook)]
    };
    m.ropes.push(RopeDesc {
        spool: None,
        nodes: vec![
            RopeNode { body: 0, place: RopePlace::Point(DVec3::ZERO), off: false },
            RopeNode { body: 1, place: rim, off },
            RopeNode { body: 2, place: RopePlace::Point(DVec3::ZERO), off: false },
        ],
        free: ends.iter().map(|(a, b)| (*b - *a).length() / (1.0 + strain)).collect(),
        ends,
        stiffness: EA,
        retardation: 0.002,
        mass: 0.0,
    });
    Solver::new(&m, Settings::default())
}

/// How far the sheave's centre lies below the straight line from the rope's fast end to the hook, m: a rope pulled
/// straight between them touches the sheave while this is under its radius.
fn below(s: &Solver) -> f64 {
    let d = (s.body_pose(2).0 - FAST).normalize();
    FAST.y * d.x - FAST.x * d.y
}

/// The hook's kinetic and potential energy, J.
fn energy(s: &Solver) -> f64 {
    let (v, _) = s.body_velocity(2);
    0.5 * KG * v.length_squared() + KG * 9.806_65 * s.body_pose(2).0.y
}

/// Steps `s` `ticks` times, checking at each that the sheave is on the rope's path exactly while the straight line
/// from the fast end to the hook passes inside it (within a micrometre of a grazing touch). Returns whether the sheave
/// left the path, whether it came back after, the rope's widest drift from its length at the start, m, the hook's
/// largest gain of energy, J, and its largest kinetic energy, J.
fn swing(s: &mut Solver, ticks: usize) -> (bool, bool, f64, f64, f64) {
    let (length, start) = (s.rope_length(0), energy(s));
    let (mut left, mut back, mut drift, mut gain, mut most) = (false, false, 0.0_f64, f64::MIN, 0.0_f64);
    for tick in 0..ticks {
        s.step();
        let on = s.rope_on(0, 1);
        let inside = below(s) - RADIUS;
        assert!(on == (inside < 0.0) || inside.abs() < 1e-6, "tick {tick}: on the path {on}, {inside} m inside");
        back |= left && on;
        left |= !on;
        drift = drift.max((s.rope_length(0) - length).abs());
        gain = gain.max(energy(s) - start);
        most = most.max(0.5 * KG * s.body_velocity(2).0.length_squared());
    }
    (left, back, drift, gain, most)
}

/// #104, part 3, as the world's #64 test: the hook struck sideways at 11 m/s swings up past the sheave's tangent, where
/// the rope runs straight from its fast end and the sheave leaves its path, then falls back and the sheave takes the
/// rope again, each at the tick the straight line crosses the rim. Over the 2.5 s of that swing the rope between its
/// ends (its spans' free lengths and the arc on the sheave) stays within 3e-5 m of its start: the solver's carry of
/// rope round a rim is first order in a tick's turn of the tangent point and drifts 2e-5 m in the half second before
/// the sheave leaves, and leaving and taking back add nothing to that. The hook gains under 0.5 % of its start's
/// kinetic energy, the world's bound.
#[test]
fn a_hook_swung_past_its_sheaves_tangent_leaves_it_and_takes_it_back() {
    let mut s = rig(DVec3::new(RADIUS, -3.0, 0.0), DVec3::new(11.0, 0.0, 0.0), false);
    let (left, back, drift, gain, _) = swing(&mut s, 600);
    assert!(left && back, "the sheave left the path: {left}, and came back: {back}");
    assert!(drift < 3e-5, "the rope's length drifted {drift} m");
    assert!(gain < 0.005 * 0.5 * KG * 121.0, "the hook gained {gain} J");
}

/// A rope laid straight past the sheave, off its path from the start, its hook let fall at rest 3.7 m to the right of
/// the sheave and 0.6 m above its centre: the hook swings down about the fast end until the rope's line passes inside
/// the rim, which takes it back at that tick, and the hook swings on under the sheave. Over 1.5 s the rope stays within
/// 3e-5 m of its length (taking it back changes it by nothing; the carry round the rim drifts as above), and the hook
/// gains under 0.5 % of the largest kinetic energy it reaches.
#[test]
fn a_rim_the_rope_lies_past_at_the_start_takes_it_back_when_the_rope_falls_onto_it() {
    let mut s = rig(DVec3::new(3.7, 0.6, 0.0), DVec3::ZERO, true);
    assert!(!s.rope_on(0, 1), "the sheave the rope was laid past is on its path");
    let (_, _, drift, gain, most) = swing(&mut s, 360);
    assert!(s.rope_on(0, 1), "the sheave did not take the rope back");
    assert!(drift < 3e-5, "the rope's length drifted {drift} m");
    assert!(gain < 0.005 * most, "the hook gained {gain} J of {most} J");
}
