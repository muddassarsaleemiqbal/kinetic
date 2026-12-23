//! A rim leaving the rope's path and taking it back, against the rope it holds.

use kn_body::Pose;
use kn_math::DVec3;
use kn_units::{KilogramsPerMeter, Meters, Newtons, Seconds};

use super::passes_inside;
use crate::rope::Span;
use crate::tangent::Circle;
use crate::{Anchor, Grip, Rope, RopeDesc, Sense, Sheave};

/// A rope made fast at 0 (10 m left of a fixed 0.5 m sheave at 1, level with its top), over the sheave to a hook at 2.
fn desc() -> RopeDesc<usize> {
    let sheave = Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(0.5),
        sense: Sense::Negative,
        grip: Grip::Turns,
        turns: 0,
    };
    RopeDesc {
        start: (0, Anchor::Point(DVec3::ZERO)),
        sheaves: vec![(1, sheave)],
        end: (2, DVec3::ZERO),
        diameter: Meters::new(0.04),
        mass: KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(1.9e7),
        retardation: Seconds::new(0.0),
        tension: Newtons::new(0.0),
    }
}

/// The bodies' poses with the hook swinging on a 3 m arm about a point under the sheave's right-hand side, `swing`
/// rad out from hanging plumb.
fn pose(swing: f64) -> impl Fn(usize) -> Pose {
    move |b: usize| match b {
        0 => Pose::at(DVec3::new(-10.0, 0.5, 0.0)),
        1 => Pose::IDENTITY,
        _ => Pose::at(DVec3::new(0.5 + 3.0 * kn_math::det::sin(swing), -3.0 * kn_math::det::cos(swing), 0.0)),
    }
}

/// The rope between its made-fast ends: the spans that hold rope and the arcs on the rims it lies on.
fn total(rope: &Rope<usize>) -> f64 {
    let spans: f64 =
        (0..rope.segments.len()).filter(|&k| rope.live(k)).filter_map(|k| rope.segments.get(k)).map(|s| s.free).sum();
    spans + 0.5 * rope.wrap(1)
}

/// #64: a hook swung up past its sheave's tangent (the rope straight from its fast end over the sheave's top to the
/// hook once the hook rises past the top's level, 1.74 rad out) takes the rope off the sheave: the sheave leaves the
/// rope's path and its two spans become one, the rope between the ends kept to 1e-9 m at every step. Swung back down,
/// the rope's straight span passes inside the sheave's rim and takes it back, split at its tangent points, the rope
/// still kept, and the sheave wraps its quarter turn again.
#[test]
fn a_hook_swung_past_its_sheaves_tangent_drops_the_sheave_and_keeps_the_rope() {
    let mut rope = Rope::new(&desc(), pose(0.0));
    let before = total(&rope);
    assert!((before - (10.0 + 0.5 * core::f64::consts::FRAC_PI_2 + 3.0)).abs() < 1e-9);
    let up = (1..=100).map(|k| 0.02 * f64::from(k));
    for swing in up.clone().chain(up.rev()).chain(core::iter::once(0.0)) {
        rope.advance(pose(swing));
        assert!((total(&rope) - before).abs() < 1e-9, "made {} m of rope at {swing}", total(&rope) - before);
        let on = rope.nodes.get(1).is_some_and(crate::Node::is_on);
        if swing > 1.8 {
            assert!(!on, "the sheave is still on the rope's path {swing} rad out");
            assert!(!rope.live(1) && rope.live(0), "the spans did not join {swing} rad out");
        } else if swing < 1.7 {
            assert!(on, "the sheave is off the rope's path {swing} rad out");
        }
    }
    assert!((rope.wrap(1) - core::f64::consts::FRAC_PI_2).abs() < 1e-9, "the sheave wraps {} rad", rope.wrap(1));
}

/// A rim takes back a rope that comes down into its groove, at a slant too, and none that passes over it 7 m to one side: a hoist's block had fallen over on its side, its
/// slack rope swung over it, and taken back it was 18 m long where 2.5 m of it was free (fuzz seed 1000002891).
#[test]
fn a_rope_beside_a_rim_is_not_taken_back() {
    let rim = Circle { centre: DVec3::ZERO, axis: DVec3::Z, radius: 0.5, sense: -1.0 };
    let at = |a: f64, b: f64| Span { a: DVec3::new(-3.0, 0.4, a), b: DVec3::new(3.0, 0.4, b) };
    assert!(passes_inside(&rim, &at(0.0, 0.0)));
    assert!(passes_inside(&rim, &at(-1.0, 1.0)), "across its groove at a slant");
    assert!(!passes_inside(&rim, &at(7.0, 7.0)) && !passes_inside(&rim, &at(-0.2, -1.5)), "beside it");
}
