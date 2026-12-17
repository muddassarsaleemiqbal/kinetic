//! Mass nodes split in and merged out, against the rope they hold and the momentum and energy they carry.

use kn_body::Pose;
use kn_math::DVec3;
use kn_units::{KilogramsPerMeter, Meters, Newtons, Seconds};

use crate::{Anchor, Grip, Lump, Rope, RopeDesc, Sense, Sheave, accrete, merge_change, restore};

/// A rope of 5.7 kg/m made fast at 0 (10 m left of a fixed 0.5 m sheave at 1, level with its top), over the sheave to
/// a hook at 2 hanging 3 m under the sheave's right-hand side.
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
        mass: KilogramsPerMeter::new(5.7),
        stiffness: Newtons::new(1.9e7),
        retardation: Seconds::new(0.0),
        tension: Newtons::new(0.0),
    }
}

/// The bodies' poses; mass nodes (3 on) stand where `nodes` says.
fn poses(nodes: Vec<DVec3>) -> impl Fn(usize) -> Pose {
    move |b: usize| match b {
        0 => Pose::at(DVec3::new(-10.0, 0.5, 0.0)),
        1 => Pose::IDENTITY,
        2 => Pose::at(DVec3::new(0.5, -3.0, 0.0)),
        n => Pose::at(nodes.get(n - 3).copied().unwrap_or_default()),
    }
}

/// A split halves the span's free length exactly, puts its node on the chord where no rim's tangent point moves, and
/// gives it half the span's mass; read again, the rope is the same to the last bit, and the design spans still number
/// two, the second now two segments. Between a sheave and a hook, whose shares are weights without inertia, the node
/// starts still; split again between it, now moving, and the hook, the new node takes its quarter of the moving node's
/// share with its momentum: the momentum of the rope's mass nodes is kept exactly, their kinetic energy never gained.
#[test]
fn a_split_keeps_the_rope_and_its_momentum() {
    let mut rope = Rope::new(&desc(), poses(Vec::new()));
    let (length, mass) = (rope.length(), rope.mass(1));
    let hook = DVec3::new(2.0, 0.0, 1.0);
    let velocity = |b: usize, _: DVec3| if b == 2 { hook } else { DVec3::ZERO };
    let (span, node) = rope.split_at(1, &poses(Vec::new()), velocity).unwrap();
    assert_eq!((node.mass, node.v), (0.5 * mass, DVec3::ZERO));
    assert_eq!(rope.split(1, span, 3), Some(2));
    assert_eq!(rope.length(), length);
    assert_eq!(rope.node_mass(2), node.mass);
    rope.advance(poses(vec![node.at]));
    assert!((rope.length() - length).abs() < 1e-12, "{} against {length}", rope.length());
    assert_eq!((rope.design_spans(), rope.design_segments(1), rope.design_node(2)), (2, Some(1..3), Some(3)));
    // The first node moving at `v`: split between it and the hook.
    let v = DVec3::new(1.0, -2.0, 0.5);
    let moving = |b: usize, _: DVec3| match b {
        2 => hook,
        3 => v,
        _ => DVec3::ZERO,
    };
    let before = rope.node_mass(2);
    let (span, second) = rope.split_at(2, &poses(vec![node.at]), moving).unwrap();
    assert_eq!(second.v, 0.5 * v);
    assert_eq!(rope.split(2, span, 4), Some(3));
    let after = rope.node_mass(2);
    assert!((after * v + second.mass * second.v - before * v).length() < 1e-12);
    let kinetic = |m: f64, u: DVec3| 0.5 * m * u.length_squared();
    assert!(kinetic(after, v) + kinetic(second.mass, second.v) < kinetic(before, v));
    assert_eq!(rope.length(), length);
    assert!(rope.merge(3) && rope.merge(2));
    assert_eq!((rope.mass_nodes(), rope.length()), (0, length));
}

/// Merging a node gains no energy where it lies on its chord at rest in a weightless rope (its stretch given back),
/// and would gain the lift of its share where it hangs under the chord at rest: a span hanging still keeps its nodes.
#[test]
fn a_merge_gains_no_energy() {
    let lump = |x: f64, y: f64| Lump { at: DVec3::new(x, y, 0.0), v: DVec3::ZERO, mass: 5.7 };
    let still = merge_change(lump(0.0, 0.0), lump(1.0, 0.0), lump(2.001, 0.0), [1.0, 1.0], 1e7, 5.7, DVec3::ZERO);
    assert!(still < 0.0, "{still}");
    let g = DVec3::new(0.0, -9.81, 0.0);
    // Hanging 0.1 m under the chord on its two spans unstretched.
    let side = 1.01_f64.sqrt();
    let hung = merge_change(lump(0.0, 0.0), lump(1.0, -0.1), lump(2.0, 0.0), [side, side], 1e7, 5.7, g);
    assert!(hung > 0.0, "{hung}");
    // Moving against each other, the neighbours stick to the node's shares, and the energy falls by the loss.
    let mut n = lump(1.0, 0.0);
    n.v = DVec3::new(0.0, 3.0, 0.0);
    let moving = merge_change(lump(0.0, 0.0), n, lump(2.0, 0.0), [1.0, 1.0], 1e7, 5.7, DVec3::ZERO);
    // Each neighbour of 5.7 kg takes 2.85 kg at 3 m/s and moves on at 1 m/s, 4.275 J each, from the node's 25.65 J.
    let lost = 2.0 * 0.5 * 8.55 - 0.5 * 5.7 * 9.0;
    assert!((moving - lost).abs() < 1e-9, "{moving} against {lost}");
}

/// The energy a merge loses is given back to the neighbours as their motion against each other across their chord,
/// in the direction they already part across it: their momentum kept exactly, their kinetic energy raised by exactly
/// what was lost, and nothing along the chord, which would stretch the rope.
#[test]
fn a_merge_gives_its_loss_back() {
    let n = Lump { at: DVec3::new(1.0, 0.0, 0.0), v: DVec3::new(0.0, 3.0, 0.0), mass: 11.4 };
    let a = Lump { at: DVec3::ZERO, v: DVec3::new(0.5, 1.0, 0.0), mass: 5.7 };
    let b = Lump { at: DVec3::new(2.0, 0.0, 0.0), v: DVec3::new(0.2, -0.5, 0.25), mass: 8.0 };
    let lost = -merge_change(a, n, b, [1.0, 1.0], 1e7, 5.7, DVec3::ZERO);
    assert!(lost > 0.0, "{lost}");
    let stuck =
        [(a, 0.5 * 5.7), (b, 0.5 * 5.7)].map(|(l, dm)| Lump { at: l.at, v: accrete(l, dm, n.v), mass: l.mass + dm });
    let (va, vb) = restore(stuck[0], stuck[1], DVec3::ZERO, lost);
    let momentum = |x: DVec3, y: DVec3| x * stuck[0].mass + y * stuck[1].mass;
    assert!((momentum(va, vb) - momentum(stuck[0].v, stuck[1].v)).length() < 1e-12);
    let kinetic = |x: DVec3, y: DVec3| 0.5 * (stuck[0].mass * x.length_squared() + stuck[1].mass * y.length_squared());
    let given = kinetic(va, vb) - kinetic(stuck[0].v, stuck[1].v);
    assert!((given - lost).abs() < 1e-9 * lost, "{given} against {lost}");
    assert!(((va - vb) - (stuck[0].v - stuck[1].v)).x.abs() < 1e-12, "the chord was stretched");
    assert_eq!(restore(stuck[0], stuck[1], DVec3::ZERO, -1.0), (stuck[0].v, stuck[1].v));
}
