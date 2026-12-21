use kn_body::Material;
use kn_math::DVec3;
use kn_units::{KilogramMetersSquared, Kilograms, Meters};

use super::{Beam, Frame, Impact, Load, Node, Scratch};
use crate::{Member, Section};

const G: f64 = 9.806_65;
/// A 0.1 m steel cube: 7.85 kg, its own inertia `m s² / 6`.
const MASS: f64 = 7.85;
const PITCH: f64 = 0.1;

/// `n` as a float.
fn real(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap())
}

fn part(at: DVec3) -> Node {
    let i = KilogramMetersSquared::new(MASS * PITCH * PITCH / 6.0);
    Node { at, mass: Kilograms::new(MASS), inertia: [i; 3] }
}

fn weld(a: usize, b: usize) -> Beam {
    let side = Meters::new(0.06);
    Beam { a, b, member: Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL } }
}

fn solve(frame: &Frame, loads: &[Load], g: DVec3) -> Vec<crate::JointLoad> {
    let mut scratch = Scratch::default();
    let (out, relief) = frame.member_loads(loads, (DVec3::ZERO, g), &mut scratch);
    assert!(relief.accel.length() < 1e-9 && relief.alpha.length() < 1e-9 || loads.len() == 1, "{relief:?}");
    out
}

/// A cantilever of `n` welded cubes held at its first: the root weld carries the weight of the parts beyond it and
/// their moment about it, `M = w L² / 2` with `w = m g / p` and `L = (n − 1) p` (Gere & Goodno, *Mechanics of
/// Materials*, 8th ed., example 4-3, its load lumped at the parts).
#[test]
fn a_cantilevers_root_weld_carries_w_l_squared_over_two() {
    let n: usize = 12;
    let nodes: Vec<Node> = (0..n).map(|i| part(DVec3::X * PITCH * real(i))).collect();
    let beams: Vec<Beam> = (1..n).map(|i| weld(i - 1, i)).collect();
    let frame = Frame::new(nodes, &beams).unwrap();
    let weight = real(n) * MASS * G;
    let moment: f64 = (0..n).map(|i| MASS * G * PITCH * real(i)).sum();
    let support = Load { node: 0, force: DVec3::Y * weight, moment: DVec3::Z * moment };
    let loads = solve(&frame, &[support], DVec3::NEG_Y * G);
    let (w, l) = (MASS * G / PITCH, PITCH * real(n - 1));
    let root = loads[0];
    assert!((root.moment.z.abs() - w * l * l / 2.0).abs() < 1e-6 * w * l * l, "{root:?} against {}", w * l * l / 2.0);
    assert!((root.force.y.abs() - MASS * G * real(n - 1)).abs() < 1e-6 * weight, "{root:?}");
    // And the last weld carries the last part alone, half a pitch out.
    let last = loads[n - 2];
    assert!((last.moment.z.abs() - MASS * G * PITCH / 2.0).abs() < 1e-6, "{last:?}");
}

/// A free row of `n` cubes pulled along its length by `F` at its last: it accelerates at `F / (n m)` and the weld
/// after part `k − 1` pulls the `k` parts before it, `F k / n` (Newton's second law for the parts on one side).
#[test]
fn a_pulled_free_row_shares_its_pull_by_the_mass_behind_each_weld() {
    let n: usize = 10;
    let nodes: Vec<Node> = (0..n).map(|i| part(DVec3::X * PITCH * real(i))).collect();
    let beams: Vec<Beam> = (1..n).map(|i| weld(i - 1, i)).collect();
    let frame = Frame::new(nodes, &beams).unwrap();
    let pull = 1000.0;
    let mut scratch = Scratch::default();
    let loads = [Load { node: n - 1, force: DVec3::X * pull, moment: DVec3::ZERO }];
    let (out, relief) = frame.member_loads(&loads, (DVec3::ZERO, DVec3::ZERO), &mut scratch);
    assert!((relief.accel.x - pull / (real(n) * MASS)).abs() < 1e-9, "{relief:?}");
    for (k, load) in out.iter().enumerate() {
        let behind = real(k + 1);
        assert!((load.force.x.abs() - pull * behind / real(n)).abs() < 1e-6 * pull, "weld {k}: {load:?}");
    }
}

/// A ladder of two equal rails, its rungs' middles held and loaded: the welds close a loop, so how the load splits is
/// statically indeterminate, and by the frame's symmetry each rail carries half the shear. A spanning tree of the
/// welds put it all through one rail.
#[test]
fn two_equal_rails_share_a_load_through_their_loop() {
    let (k, rung): (usize, usize) = (10, 4);
    let mut nodes = Vec::new();
    let mut beams = Vec::new();
    let rail = |nodes: &mut Vec<Node>, beams: &mut Vec<Beam>, z: f64| -> Vec<usize> {
        let start = nodes.len();
        for i in 0..=k {
            nodes.push(part(DVec3::new(PITCH * real(i), 0.0, z)));
            if i > 0 {
                beams.push(weld(nodes.len() - 2, nodes.len() - 1));
            }
        }
        (start..nodes.len()).collect()
    };
    let a = rail(&mut nodes, &mut beams, 0.0);
    let b = rail(&mut nodes, &mut beams, PITCH * real(rung));
    // A rung at each end: parts between the rails, the middle one at index `middle`.
    let mut middles = Vec::new();
    for (&ea, &eb, x) in [(&a[0], &b[0], 0.0), (&a[k], &b[k], PITCH * real(k))] {
        let mut prev = ea;
        for j in 1..rung {
            nodes.push(part(DVec3::new(x, 0.0, PITCH * real(j))));
            beams.push(weld(prev, nodes.len() - 1));
            prev = nodes.len() - 1;
            if j == rung / 2 {
                middles.push(prev);
            }
        }
        beams.push(weld(prev, eb));
    }
    let frame = Frame::new(nodes, &beams).unwrap();
    let p = 5000.0;
    let l = PITCH * real(k);
    let loads = [
        Load { node: middles[0], force: DVec3::Y * p, moment: DVec3::Z * p * l },
        Load { node: middles[1], force: DVec3::NEG_Y * p, moment: DVec3::ZERO },
    ];
    let out = solve(&frame, &loads, DVec3::ZERO);
    for (rail, first) in [("a", 0), ("b", k)] {
        let shear = out[first + 3].shear().value();
        assert!((shear - p / 2.0).abs() < 1e-6 * p, "rail {rail}: shear {shear} N against {}", p / 2.0);
    }
}

/// A load at the centre of a ring of parts, as a wheel's axle load in its hub, spreads round the ring with its force
/// and its moment kept (RBE3's balance), each part taking an equal share of the force.
#[test]
fn a_load_off_the_parts_spreads_over_them_with_its_resultant_kept() {
    let n = 15;
    let nodes: Vec<Node> = (0..n)
        .map(|k| {
            let a = core::f64::consts::TAU * real(k) / real(n);
            part(DVec3::new(0.0, 0.45 * a.cos(), 0.45 * a.sin()))
        })
        .collect();
    let mut beams: Vec<Beam> = (1..n).map(|k| weld(k - 1, k)).collect();
    beams.push(weld(n - 1, 0));
    let frame = Frame::new(nodes, &beams).unwrap();
    let (at, force, moment) =
        (DVec3::new(0.05, 0.0, 0.0), DVec3::new(300.0, -25_000.0, 800.0), DVec3::new(40.0, 900.0, -1200.0));
    let mut out = Vec::new();
    frame.spread(at, force, moment, &mut out);
    let total: DVec3 = out.iter().map(|l| l.force).sum();
    let about: DVec3 = out.iter().map(|l| l.moment + (frame.node_at(l.node) - at).cross(l.force)).sum();
    assert!((total - force).length() < 1e-9 * force.length(), "{total} against {force}");
    assert!((about - moment).length() < 1e-6 * force.length(), "{about} against {moment}");
    assert_eq!(out.iter().filter(|l| l.force != DVec3::ZERO).count(), n);
}

/// Cases solved together, eight at a time and the ninth alone, give each case's own answer bit for bit.
#[test]
fn cases_solved_together_match_each_solved_alone() {
    let n: usize = 10;
    let nodes: Vec<Node> = (0..n).map(|i| part(DVec3::new(PITCH * real(i), 0.0, PITCH * real(i % 3)))).collect();
    let beams: Vec<Beam> = (1..n).map(|i| weld(i - 1, i)).collect();
    let frame = Frame::new(nodes, &beams).unwrap();
    let loads: Vec<[Load; 1]> = (0..9)
        .map(|k| [Load { node: k + 1, force: DVec3::new(real(k), 100.0, -real(k * k)), moment: DVec3::Z * real(k) }])
        .collect();
    let spin = |k: usize| DVec3::new(0.1, real(k) * 0.2, 0.0);
    let cases: Vec<(&[Load], DVec3, DVec3)> =
        loads.iter().enumerate().map(|(k, l)| (l.as_slice(), spin(k), DVec3::NEG_Y * G)).collect();
    let mut scratch = Scratch::default();
    let together = frame.member_loads_many(&cases, &mut scratch);
    assert_eq!(together.len(), 9);
    for (k, (members, relief)) in together.iter().enumerate() {
        let (alone, relief_alone) = frame.member_loads(&loads[k], (spin(k), DVec3::NEG_Y * G), &mut scratch);
        assert_eq!(*relief, relief_alone, "case {k}");
        for (a, b) in members.iter().zip(&alone) {
            let bits = |v: DVec3| v.to_array().map(f64::to_bits);
            assert_eq!((bits(a.force), bits(a.moment)), (bits(b.force), bits(b.moment)), "case {k}");
        }
    }
}

/// The round 19 review, finding 10: nodes nearly in a line, (−1, 0, 0), (1, 0, 0) and (0, 1e-7, 0) m, take the line's
/// branch of the spread; a unit moment about y at (0, 1, 0) keeps its resultant to 1e-12, with the nodes numbered in
/// either order. The rest was taken as the moment across the line's axis, which the nodes' slight tilt carries as
/// `J` times the rate, not exactly: about 1e-7 N·m was lost.
#[test]
fn a_moment_spread_over_nodes_nearly_in_a_line_keeps_its_resultant() {
    let points = [DVec3::NEG_X, DVec3::X, DVec3::new(0.0, 1e-7, 0.0)];
    for order in [[0, 1, 2], [2, 1, 0], [1, 2, 0]] {
        let nodes: Vec<Node> = order.iter().map(|&k| part(points[k])).collect();
        let frame = Frame::new(nodes, &[weld(0, 1), weld(1, 2)]).unwrap();
        let (at, moment) = (DVec3::Y, DVec3::Y);
        let mut out = Vec::new();
        frame.spread(at, DVec3::ZERO, moment, &mut out);
        let total: DVec3 = out.iter().map(|l| l.force).sum();
        let about: DVec3 = out.iter().map(|l| l.moment + (frame.node_at(l.node) - at).cross(l.force)).sum();
        assert!(total.length() < 1e-12, "{order:?}: a net force {total}");
        assert!((about - moment).length() < 1e-12, "{order:?}: {about} against {moment}");
    }
}

/// The round 18 review, finding 4: a moment spread over nodes in a line, numbered so the nearest is the last picked.
/// The forces carry the moment across the line and the nearest node the rest, along it; their resultant about the
/// load's point is the moment, to 1e-12. The line's axis was taken from the last node to the nearest, zero here, so the
/// moment along the line was dropped and the part across it carried at `1 / sin²θ` (twice at 45°).
#[test]
fn a_moment_spread_over_nodes_in_a_line_keeps_its_resultant() {
    let nodes: Vec<Node> = [0.0, 0.02, 0.04].into_iter().map(|x| part(DVec3::new(x, 0.0, 0.0))).collect();
    let frame = Frame::new(nodes, &[weld(0, 1), weld(1, 2)]).unwrap();
    let (at, moment) = (DVec3::new(0.04, 0.03, 0.0), DVec3::new(1.0, 1.0, 0.0));
    let mut out = Vec::new();
    frame.spread(at, DVec3::ZERO, moment, &mut out);
    assert_eq!(out.iter().filter(|l| l.force != DVec3::ZERO).count(), 3, "{out:?}");
    let total: DVec3 = out.iter().map(|l| l.force).sum();
    let about: DVec3 = out.iter().map(|l| l.moment + (frame.node_at(l.node) - at).cross(l.force)).sum();
    assert!(total.length() < 1e-12, "a net force {total}");
    assert!((about - moment).length() < 1e-12 * moment.length(), "{about} against {moment}");
}

/// A simply supported row of welded cubes, `n` (odd) of them over a span `L`, struck at its middle: its local
/// stiffness is `48 E I / L³` (Gere & Goodno, *Mechanics of Materials*, 8th ed., table H-2, case 4, exact at the nodes
/// for beam elements), and its modal mass the Rayleigh sum `Σ m w(x)² / w(L/2)²` over the parts, with the deflection
/// shape `w(x) = x (3 L² − 4 x²)` for `x ≤ L / 2` (the same case).
#[test]
fn a_simply_supported_beam_struck_at_its_middle_is_forty_eight_e_i_over_l_cubed() {
    let n: usize = 21;
    let nodes: Vec<Node> = (0..n).map(|i| part(DVec3::X * PITCH * real(i))).collect();
    let beams: Vec<Beam> = (1..n).map(|i| weld(i - 1, i)).collect();
    let frame = Frame::new(nodes, &beams).unwrap();
    let l = PITCH * real(n - 1);
    let supports = [(DVec3::ZERO, DVec3::Y), (DVec3::X * l, DVec3::Y)];
    let mut scratch = Scratch::default();
    let impact = frame.impact(DVec3::X * l / 2.0, DVec3::NEG_Y, &supports, &mut scratch).unwrap();
    let ei = 210e9 * 0.06_f64.powi(4) / 12.0;
    let k = 48.0 * ei / (l * l * l);
    assert!((impact.stiffness - k).abs() < 1e-9 * k, "{impact:?} against {k}");
    let shape = |x: f64| {
        let x = x.min(l - x);
        x * (3.0 * l * l - 4.0 * x * x)
    };
    let middle = shape(l / 2.0);
    let mass: f64 = (0..n).map(|i| MASS * (shape(PITCH * real(i)) / middle).powi(2)).sum();
    assert!((impact.mass - mass).abs() < 1e-9 * mass, "{impact:?} against {mass}");
    // Near the continuous beam's 17/35 of its mass.
    assert!((impact.mass / (MASS * real(n)) - 17.0 / 35.0).abs() < 0.05, "{impact:?}");
    // Each support takes half the blow.
    for r in &impact.reactions {
        assert!((r - 0.5).abs() < 1e-9, "{impact:?}");
    }
}

/// The same beam struck along its length, held only across it: nothing holds the blow, so there is no stiffness to
/// give.
#[test]
fn a_blow_the_supports_cannot_hold_has_no_stiffness() {
    let n: usize = 5;
    let nodes: Vec<Node> = (0..n).map(|i| part(DVec3::X * PITCH * real(i))).collect();
    let beams: Vec<Beam> = (1..n).map(|i| weld(i - 1, i)).collect();
    let frame = Frame::new(nodes, &beams).unwrap();
    let supports = [(DVec3::ZERO, DVec3::Y), (DVec3::X * 0.4, DVec3::Y)];
    let mut scratch = Scratch::default();
    assert_eq!(frame.impact(DVec3::X * 0.2, DVec3::X, &supports, &mut scratch), None);
}

/// The energy-equivalent load of a mass `m` closing at `v` on a spring `k` with no mass of its own is `v √(k m)`:
/// all its kinetic energy `m v² / 2` stored as `F² / (2 k)` (Gere & Goodno, §2.8, eq. 2-55 with no drop height).
#[test]
fn an_impact_on_a_massless_spring_stores_all_its_energy() {
    let (k, m, v) = (3.0e6, 400.0, 6.0);
    let force = Impact { stiffness: k, ..Impact::default() }.load(m, v);
    assert!((force * force / (2.0 * k) - m * v * v / 2.0).abs() < 1e-9 * m * v * v, "{force}");
}

/// A held frame's determinate part passes its load whole: a weld from a held node to a part loaded with 1 kN down and
/// 50 N·m puts exactly their opposite on the part (statics).
#[test]
fn a_held_cantilever_holds_its_load_exactly() {
    let points = [DVec3::ZERO, DVec3::new(0.5, 0.0, 0.0)];
    let load = Load { node: 1, force: DVec3::new(0.0, -1000.0, 0.0), moment: DVec3::new(0.0, 0.0, 50.0) };
    let out = super::held_end_loads(&points, &[true, false], &[weld(0, 1)], &[load]).unwrap();
    assert!((out[0].force + load.force).length() < 1e-9, "{:?}", out[0]);
    assert!((out[0].moment + load.moment).length() < 1e-9, "{:?}", out[0]);
}

/// A portal: two columns 2 m high held at their feet 2 m apart, a beam welded to their tops, 1 kN down at the beam's
/// middle (issue #144). Each cap weld carries half the load, 500 N, by symmetry, and the two thrust alike; the rigid
/// solve's spanning tree put all of it on one side.
#[test]
fn a_held_portal_shares_its_load_between_its_columns() {
    let points = [
        DVec3::ZERO,
        DVec3::new(0.0, 1.0, 0.0),
        DVec3::new(1.0, 2.0, 0.0),
        DVec3::new(2.0, 1.0, 0.0),
        DVec3::new(2.0, 0.0, 0.0),
    ];
    let held = [true, false, false, false, true];
    let beams = [weld(0, 1), weld(1, 2), weld(2, 3), weld(3, 4)];
    let load = Load { node: 2, force: DVec3::new(0.0, -1000.0, 0.0), moment: DVec3::ZERO };
    let out = super::held_end_loads(&points, &held, &beams, &[load]).unwrap();
    // On the beam's node from the left cap; on the right column's node from the right cap (the beam pushes down).
    let (left, right) = (out[1].force, out[2].force);
    assert!((left.y - 500.0).abs() < 1e-6 && (right.y + 500.0).abs() < 1e-6, "{left:?} {right:?}");
    assert!((left.x - right.x).abs() < 1e-6, "thrust {left:?} {right:?}");
    assert!(left.x.abs() > 1.0, "a fixed portal's feet thrust: {left:?}");
}
