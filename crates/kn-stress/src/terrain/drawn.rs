//! What a drawing shows of the scenes' machines whose solver has one box on wheels or shoes: a dozer with its blade on its arms and rams, or
//! with a ripper; a tractor and the plough it carries; and a roller's two frames on its drum and its tyres. Their boxes are not drawn with them
//! ([`Moving::clad`]).
//!
//! The parts stand where the scene's tools and wheels are. The rest of their sizes are **estimates** of each class.

use kn_math::{DQuat, DVec3};
use kn_physics::Pose;
use kn_terrain_soil::SoilKind;

use crate::seen::{Moving, Piece};

/// How fast a tool is lifted or let down, m/s, and how high it is carried, m.
const LIFTS: f64 = 0.5;
pub(crate) const CARRIED: f64 = 0.8;
/// How far under a tractor's frame its rear axle is, and under a pickup's both of its, m.
pub(crate) const AXLE: f64 = 0.8;
pub(crate) const SILL: f64 = 0.5;

/// How high over its work a tool stands after `dt`, m, that stood `now` high and is to be `up`, or down at its work: a scene's tool is out of the
/// ground at once, and what is seen of it goes up as rams take it.
pub(crate) fn lifted(now: f64, up: bool, dt: f64) -> f64 {
    let step = LIFTS * dt;
    now + ((if up { CARRIED } else { 0.0 }) - now).clamp(-step, step)
}

/// The dozer's body on its frame `on`, 5 m by 1.5 m by 3.4 m over tracks 1.4 m to the side.
pub(crate) fn dozer(on: &Pose, out: &mut Moving) {
    out.blocks(
        on,
        &[
            (Piece::Steel, [4.3, 0.6, 1.9], [-0.1, -0.12, 0.0]),
            (Piece::Painted, [2.5, 0.95, 1.36], [1.03, 0.6, 0.0]),
            (Piece::Steel, [0.08, 0.7, 1.1], [2.31, 0.6, 0.0]),
            (Piece::Painted, [2.3, 0.3, 2.3], [-1.3, 0.3, 0.0]),
            (Piece::Painted, [1.3, 0.75, 1.7], [-0.85, 0.8, 0.0]),
            (Piece::Glass, [1.2, 0.72, 1.6], [-0.85, 1.5, 0.0]),
            (Piece::Painted, [1.5, 0.1, 1.8], [-0.85, 1.9, 0.0]),
            (Piece::Painted, [1.0, 0.7, 2.1], [-1.95, 0.75, 0.0]),
        ],
    );
    // Its exhaust.
    out.round(on, Piece::Barrel, [0.9, 0.12], (DVec3::new(1.5, 1.45, 0.3), DVec3::Y));
}

/// Its blade, `wide` with its `edge` in the frame `on`, `up` over its work: the mouldboard, the arms from their pins beside the hull and the two
/// rams from its nose.
pub(crate) fn blade(on: &Pose, (edge, wide): (DVec3, f64), up: f64, out: &mut Moving) {
    let edge = edge + DVec3::Y * up;
    // Its face goes up and back from the edge and over at the top, in three plates.
    let mut foot = edge;
    for (long, slope) in [(0.55, 120.0_f64), (0.6, 92.0), (0.6, 66.0)] {
        let along = DQuat::from_rotation_z(slope.to_radians()) * DVec3::X;
        let end = foot + along * long;
        out.beam(on, Piece::Painted, ([foot, end], DVec3::Z), [0.06, wide]);
        foot = end;
    }
    let back = edge + DVec3::new(-0.42, 0.45, 0.0);
    out.blocks(on, &[(Piece::Painted, [0.3, 0.35, 0.8 * wide], [back.x, back.y, 0.0])]);
    for z in [-0.99, 0.99] {
        // The arm turns about its pin, whose end is inside the hull's side.
        let pin = DVec3::new(-0.2, -0.35, z);
        let way = (back.with_z(z) - pin).normalize_or(DVec3::X);
        out.beam(on, Piece::Painted, ([back.with_z(z) - way * 2.7, back.with_z(z)], DVec3::Z), [0.26, 0.14]);
    }
    for z in [-0.78, 0.78] {
        let nose = DVec3::new(1.9, 1.0, z);
        out.blocks(on, &[(Piece::Steel, [0.24, 0.24, 0.24], [nose.x, nose.y, z])]);
        let eye = back + DVec3::new(-0.13, 0.0, z);
        out.ram([nose, eye].map(|p| on.transform_point(p)), [0.77, 0.15]);
    }
}

/// Its ripper: shanks whose tips are `tips` in the frame `on` at their work, on a beam that two rams lift.
pub(crate) fn ripper(on: &Pose, tips: &[DVec3], up: f64, out: &mut Moving) {
    let Some(first) = tips.first() else { return };
    let beam = DVec3::new(first.x + 0.1, first.y + 1.15 + up, 0.0);
    out.blocks(on, &[(Piece::Painted, [0.35, 0.4, 2.6], [beam.x, beam.y, 0.0])]);
    for tip in tips {
        let tip = *tip + DVec3::Y * up;
        out.beam(on, Piece::Steel, ([tip, tip + DVec3::new(-0.16, 0.35, 0.0)], DVec3::Z), [0.1, 0.1]);
        out.blocks(on, &[(Piece::Steel, [0.24, 1.2, 0.09], [tip.x - 0.12, tip.y + 0.85, tip.z])]);
    }
    for z in [-0.7, 0.7] {
        let hull = DVec3::new(-2.0, -0.2, z);
        let way = (hull - beam.with_z(z)).normalize_or(DVec3::X);
        out.beam(on, Piece::Painted, ([beam.with_z(z), beam.with_z(z) + way * 1.55], DVec3::Z), [0.2, 0.16]);
        let foot = DVec3::new(-2.3, 0.75, 0.7 * z);
        let eye = beam + DVec3::new(0.0, 0.1, 0.7 * z);
        out.ram([foot, eye].map(|p| on.transform_point(p)), [0.9, 0.14]);
    }
}

/// The tractor's body on its frame `on`, 4.4 m by 1.6 m, its rear axle at `rear` and its front one at `front` in that frame.
pub(crate) fn tractor(on: &Pose, [rear, front]: [DVec3; 2], out: &mut Moving) {
    out.blocks(
        on,
        &[
            (Piece::Steel, [3.9, 0.5, 0.5], [0.3, rear.y + 0.12, 0.0]),
            (Piece::Painted, [2.15, 0.8, 0.8], [1.325, -0.08, 0.0]),
            (Piece::Steel, [0.06, 0.6, 0.66], [2.41, -0.06, 0.0]),
            (Piece::Steel, [0.3, 0.3, 0.3], [front.x, front.y + 0.1, 0.0]),
            (Piece::Painted, [1.35, 0.75, 1.12], [-0.4, -0.15, 0.0]),
            (Piece::Glass, [1.3, 0.95, 1.08], [-0.42, 0.65, 0.0]),
            (Piece::Painted, [1.45, 0.1, 1.35], [-0.42, 1.15, 0.0]),
        ],
    );
    out.round(on, Piece::Barrel, [1.6, 0.2], (rear, DVec3::Z));
    out.round(on, Piece::Barrel, [1.6, 0.14], (front, DVec3::Z));
    out.round(on, Piece::Barrel, [0.8, 0.09], (DVec3::new(0.9, 0.7, 0.3), DVec3::Y));
}

/// The guards over its rear wheels, whose axle is at `rear`.
pub(crate) fn guards(on: &Pose, rear: DVec3, out: &mut Moving) {
    for z in [-0.9, 0.9] {
        out.blocks(on, &[(Piece::Painted, [1.3, 0.08, 0.72], [rear.x, rear.y + 0.95, z])]);
    }
}

/// The plough on its three-point hitch: its bodies' shares at `shares` in the frame `on` at their work, each `wide`, turning their slices
/// toward −z or +z as `turns` has it, rad.
pub(crate) fn plough(on: &Pose, shares: &[DVec3], (wide, turns): (f64, f64), up: f64, out: &mut Moving) {
    let (Some(first), Some(last)) = (shares.first(), shares.last()) else { return };
    let over = DVec3::Y * (0.85 + up);
    let (a, b) = (*first + over, *last + over);
    let along = (a - b).normalize_or(DVec3::X);
    out.beam(on, Piece::Painted, ([b - along * 0.3, a + along * 0.5], DVec3::Y), [0.16, 0.18]);
    for share in shares {
        let share = *share + DVec3::Y * up;
        // The share runs level under the slice, the board turns it over, and the leg holds both.
        out.block(on, (Piece::Steel, [0.3, 0.03, wide]), share + DVec3::X * -0.12, DQuat::IDENTITY);
        let board = share + DVec3::new(-0.38, 0.22, 0.0);
        let turn = DQuat::from_rotation_y(-turns) * DQuat::from_rotation_x(0.3 * turns.signum());
        out.block(on, (Piece::Steel, [0.6, 0.42, 0.03]), board, turn);
        out.blocks(on, &[(Piece::Painted, [0.12, 0.72, 0.06], [share.x - 0.15, share.y + 0.5, share.z])]);
    }
    // Its headstock, the lower links and the upper one, and the rams that lift them.
    let head = DVec3::new(a.x + 0.35, a.y - 0.15, 0.0);
    out.blocks(
        on,
        &[
            (Piece::Painted, [0.12, 0.14, 1.9], [head.x, head.y, 0.0]),
            (Piece::Painted, [0.1, 0.8, 0.1], [head.x, head.y + 0.35, 0.0]),
        ],
    );
    let hull = |y: f64, z: f64| DVec3::new(-1.3, y, z);
    for (from, to) in [
        (DVec3::new(head.x, head.y, -0.42), hull(-0.95, -0.2)),
        (DVec3::new(head.x, head.y, 0.42), hull(-0.95, 0.2)),
        (head + DVec3::Y * 0.68, hull(-0.45, 0.0)),
    ] {
        let way = (to - from).normalize_or(DVec3::X);
        out.beam(on, Piece::Steel, ([from, from + way * 1.35], DVec3::Z), [0.07, 0.05]);
    }
    for side in [-1.0, 1.0] {
        let from = DVec3::new(head.x, head.y, 0.42 * side);
        let eye = from + (hull(-0.95, 0.2 * side) - from).normalize_or(DVec3::X) * 0.45;
        out.ram([DVec3::new(-1.0, 0.1, 0.3 * side), eye].map(|p| on.transform_point(p)), [1.0, 0.1]);
    }
}

/// A roller's measures: its drum's axle in its front frame, the joint in each frame, and its tyres' axle in the rear one; the drum's radius and width.
pub(crate) struct Rolls {
    pub(crate) drum: DVec3,
    pub(crate) joint: [DVec3; 2],
    pub(crate) axle: DVec3,
    pub(crate) size: [f64; 2],
}

/// A roller's two frames at `front` and `rear`, the one a yoke about its drum and the other its engine and its driver's place, with the rams that
/// steer it.
pub(crate) fn roller([front, rear]: [&Pose; 2], of: &Rolls, out: &mut Moving) {
    let [r, wide] = of.size;
    let d = of.drum;
    let aside = 0.5 * wide + 0.12;
    for z in [-aside, aside] {
        out.blocks(front, &[(Piece::Painted, [2.0 * r + 0.55, 0.36, 0.14], [d.x, d.y, z])]);
        // The motors in its ends: the drive's on the one, the shaker's on the other.
        out.round(front, Piece::Barrel, [0.26, 0.34], (DVec3::new(d.x, d.y, z * 1.06), DVec3::Z));
    }
    let bow = r + 0.2;
    out.blocks(
        front,
        &[
            (Piece::Painted, [0.22, 0.46, 2.0 * aside + 0.16], [d.x - bow, d.y, 0.0]),
            (Piece::Painted, [0.18, 0.3, 2.0 * aside + 0.16], [d.x + bow, d.y, 0.0]),
            // Its scraper, a finger off the drum.
            (Piece::Steel, [0.05, 0.14, wide - 0.06], [d.x - r - 0.045, d.y - 0.12, 0.0]),
        ],
    );
    let [near, far] = of.joint;
    let neck = d.x - bow;
    out.blocks(front, &[(Piece::Painted, [neck - near.x + 0.12, 0.2, 0.4], [0.5 * (neck + near.x), near.y, 0.0])]);
    out.round(rear, Piece::Plunger, [0.62, 0.13], (far, DVec3::Y));
    let axle = of.axle;
    out.blocks(
        rear,
        &[
            (Piece::Painted, [0.5, 0.12, 0.44], [far.x - 0.14, far.y + 0.19, 0.0]),
            (Piece::Painted, [0.5, 0.12, 0.44], [far.x - 0.14, far.y - 0.19, 0.0]),
            (Piece::Painted, [2.3, 0.5, 0.84], [far.x - 1.4, far.y, 0.0]),
            (Piece::Steel, [1.9, 0.6, 0.8], [far.x - 1.45, far.y + 0.5, 0.0]),
            // The engine under its hood behind, over the tyres.
            (Piece::Painted, [1.5, 0.75, 1.5], [axle.x - 0.35, 0.7, 0.0]),
            (Piece::Steel, [0.05, 0.6, 1.2], [axle.x - 1.11, 0.7, 0.0]),
            // The driver's floor, his seat, his wheel's column and the roof over him on its four posts.
            (Piece::Steel, [1.1, 0.1, 1.6], [far.x - 0.68, 0.28, 0.0]),
            (Piece::Steel, [0.5, 0.45, 0.5], [far.x - 0.9, 0.52, 0.0]),
            (Piece::Steel, [0.12, 0.6, 0.5], [far.x - 1.12, 0.95, 0.0]),
            (Piece::Painted, [0.16, 0.75, 0.4], [far.x - 0.22, 0.68, 0.0]),
            (Piece::Painted, [1.35, 0.08, 1.7], [far.x - 0.68, 2.15, 0.0]),
        ],
    );
    out.round(rear, Piece::Barrel, [1.1, 0.2], (axle, DVec3::Z));
    for (x, z) in [(-0.16, -0.76), (-0.16, 0.76), (-1.22, -0.76), (-1.22, 0.76)] {
        out.blocks(rear, &[(Piece::Steel, [0.07, 1.85, 0.07], [far.x + x, 1.24, z])]);
    }
    for z in [-0.32, 0.32] {
        let foot = rear.transform_point(far + DVec3::new(-0.42, 0.0, 1.05 * z));
        let eye = front.transform_point(DVec3::new(neck, near.y, z));
        out.ram([foot, eye], [0.65, 0.1]);
    }
}

/// A pickup's body on its frame `on`, 4.6 m by 1 m by 1.8 m over axles 1.4 m from its middle, whose wheels stand a metre high.
pub(crate) fn pickup(on: &Pose, out: &mut Moving) {
    out.blocks(
        on,
        &[
            (Piece::Steel, [4.3, 0.24, 1.0], [0.0, -0.42, 0.0]),
            (Piece::Steel, [1.2, 0.45, 1.1], [1.5, -0.1, 0.0]),
            (Piece::Painted, [1.36, 0.5, 1.7], [1.6, 0.31, 0.0]),
            (Piece::Painted, [1.4, 0.9, 1.7], [0.17, 0.05, 0.0]),
            (Piece::Glass, [1.25, 0.5, 1.5], [0.1, 0.72, 0.0]),
            (Piece::Painted, [1.2, 0.07, 1.55], [0.05, 0.99, 0.0]),
            (Piece::Steel, [1.5, 0.4, 1.0], [-1.4, -0.12, 0.0]),
            (Piece::Painted, [1.72, 0.1, 1.7], [-1.42, 0.11, 0.0]),
            (Piece::Painted, [1.72, 0.42, 0.07], [-1.42, 0.35, -0.81]),
            (Piece::Painted, [1.72, 0.42, 0.07], [-1.42, 0.35, 0.81]),
            (Piece::Painted, [0.07, 0.42, 1.6], [-2.24, 0.35, 0.0]),
        ],
    );
}

/// How far a truck's bed is tipped, rad, and how fast its ram takes it there, rad/s.
const TIPPED: f64 = 0.8;
const TIPS: f64 = 0.16;
/// Its hinge at the rear of its deck, in its frame, m.
const HINGE: DVec3 = DVec3::new(-2.0, 0.5, 0.0);

/// How far a truck's bed has gone up after `dt`, rad, that was `now` up and goes `up`, or down.
pub(crate) fn tipped(now: f64, up: bool, dt: f64) -> f64 {
    let step = TIPS * dt;
    now + ((if up { TIPPED } else { 0.0 }) - now).clamp(-step, step)
}

/// A dump truck's body on its frame `on`, 6 m by 1.2 m by 2.4 m over axles 2 m from its middle, its bed `up` rad on its ram with `soil` in it: its
/// kind and how deep it lies, m.
pub(crate) fn truck(on: &Pose, (soil, deep): (SoilKind, f64), up: f64, out: &mut Moving) {
    out.blocks(
        on,
        &[
            (Piece::Steel, [5.7, 0.34, 1.0], [0.0, -0.3, 0.0]),
            (Piece::Steel, [3.6, 0.3, 1.5], [-0.35, 0.12, 0.0]),
            (Piece::Painted, [1.05, 1.4, 2.3], [2.7, 0.86, 0.0]),
            (Piece::Glass, [0.95, 0.62, 2.34], [2.78, 1.12, 0.0]),
            (Piece::Steel, [0.5, 0.56, 1.3], [2.9, -0.2, 0.0]),
            (Piece::Painted, [0.12, 0.3, 2.3], [3.18, -0.3, 0.0]),
        ],
    );
    let bed = on.compose(&Pose::new(HINGE, DQuat::from_rotation_z(up)));
    out.blocks(
        &bed,
        &[
            (Piece::Painted, [4.02, 0.14, 2.3], [1.98, 0.06, 0.0]),
            (Piece::Painted, [4.0, 1.0, 0.08], [2.0, 0.6, -1.12]),
            (Piece::Painted, [4.0, 1.0, 0.08], [2.0, 0.6, 1.12]),
            (Piece::Painted, [0.08, 1.15, 2.2], [3.94, 0.67, 0.0]),
        ],
    );
    // Its tailgate hangs from its top and stands open as the bed goes up under it.
    let gate = bed.compose(&Pose::new(DVec3::new(0.02, 1.08, 0.0), DQuat::from_rotation_z(-1.1 * up)));
    out.blocks(&gate, &[(Piece::Painted, [0.07, 0.92, 2.12], [0.0, -0.47, 0.0])]);
    let size = DVec3::new(3.82, deep + 0.02, 2.14);
    let lies = bed.compose(&Pose::at(DVec3::new(1.98, 0.1 + 0.5 * size.y, 0.0)));
    out.pieces.push((Piece::Soil(soil), size, lies));
    let ends = [on.transform_point(DVec3::new(0.6, -0.2, 0.0)), bed.transform_point(DVec3::new(3.0, 0.0, 0.0))];
    out.telescopic(ends, 0.75, ([0.2, 0.17, 0.14, 0.11], 0.56));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::seen::tests::rams;
    use crate::terrain::dozer::WIDTH;
    use crate::terrain::tillage;

    /// From its work to where it is carried, a tool is no farther from its machine than its two rams reach, and no nearer than they are long.
    #[test]
    fn a_tool_is_lifted_within_its_rams_stroke() {
        let on = Pose::at(DVec3::Y);
        let [ploughs, shanks] =
            [tillage::tractor(), tillage::dozer()].map(|k| k.tines.iter().map(|t| t.at).collect::<Vec<_>>());
        let mut up = 0.0;
        for _ in 0..=100 {
            let mut out = Moving::default();
            blade(&on, (DVec3::new(3.1, -0.7, 0.0), WIDTH), up, &mut out);
            ripper(&on, &shanks, up, &mut out);
            plough(&on, &ploughs, (0.35, 0.7), up, &mut out);
            assert_eq!(rams(&out), 6);
            up = lifted(up, true, 0.02);
        }
        assert!((up - CARRIED).abs() < 1e-12 && lifted(up, false, 10.0) == 0.0);
    }

    /// The last tube of a truck's ram is at its bed's eye wherever that is on its way up.
    #[test]
    fn a_trucks_bed_is_up_as_far_as_its_ram_is_out() {
        let on = Pose::at(DVec3::Y);
        let mut up = 0.0;
        for _ in 0..=100 {
            let mut out = Moving::default();
            truck(&on, (SoilKind::Loam, 0.8), up, &mut out);
            let (what, size, at) = *out.pieces.last().unwrap();
            let end = at.transform_point(DVec3::X * (0.5 * size.x));
            let eye = on.compose(&Pose::new(HINGE, DQuat::from_rotation_z(up))).transform_point(DVec3::X * 3.0);
            assert!(what == Piece::Plunger && end.distance(eye) < 0.06, "{up:.2} rad: {end} at {eye}");
            up = tipped(up, true, 0.06);
        }
        assert!((up - TIPPED).abs() < 1e-12);
    }
}
