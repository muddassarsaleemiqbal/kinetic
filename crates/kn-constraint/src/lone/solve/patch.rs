//! A constraint's friction as one patch (#79): a force at its points' centre on the Coulomb disk of `μ Σ λ_n`, and a
//! twist about the normal within `μ Σ λ_n,i d_i` (the torsional friction of a flat patch as its points' own friction
//! about its centre bounds it; Goyal, Ruina and Papadopoulos, "Planar sliding with dry friction", *Wear* 143, 1991,
//! the limit surface; PhysX's patch friction is the same).
//!
//! Point by point, each friction within its own `μ λ_n,i`, a box on a slope at 74 % of its friction crept 2 mm/s until
//! it slept: the tipping moment loads the downhill corners, the uphill corner sat at its own limit, the last corner
//! used a ninth of its own, and one sweep a pass cannot move the friction from one corner to another. The patch takes
//! the whole manifold's friction at once.
//!
//! The patch's impulses are kept on the points, so the warm start, the readout and the contact set see points as
//! before: the force spread equally, `F / N`, and the twist as `τ (n × d_i) / Σ |d_i|²`; with the centre the points'
//! plain mean (`Σ d_i = 0`) the two read back exactly as `F = Σ t_i` and `τ = Σ d_i × t_i · n`.

use super::{Ends, Row};
use crate::lone::bundle::{AXES, Arm, MAX_POINTS, Point};
use crate::lone::wide::{LANES, Mask, WSym, WVec, Wide, part};
use crate::solve::disk_block;

/// Solves the friction of the points `points` (the first `used`; lane `k`'s present where `has[k]`) as one patch, after
/// their normals, with friction coefficient `friction` and the drift folded in by `fold`.
#[inline(always)]
pub(super) fn friction(
    e: &mut Ends,
    points: &mut [Point; MAX_POINTS],
    has: &[Mask; MAX_POINTS],
    used: usize,
    friction: Wide,
    fold: Wide,
    inv_inertia: &[WSym; 2],
) {
    let one = Wide::splat(1.0);
    let flag = |m: Mask| Wide::select(m, one, Wide::ZERO);
    // The centre, the points' plain mean, on each side.
    let (mut count, mut ca, mut cb) = (Wide::ZERO, WVec::ZERO, WVec::ZERO);
    for (q, &on) in points.iter().zip(has).take(used) {
        let f = flag(on);
        count = count + f;
        ca = ca + q.ra.scale(f);
        cb = cb + q.rb.scale(f);
    }
    let live = count.gt(Wide::ZERO);
    if !live.any() {
        return;
    }
    let share = Wide::select(live, one.over(count), Wide::ZERO);
    let (ca, cb) = (ca.scale(share), cb.scale(share));
    // Each point's offset from the centre in the friction plane, the old force and twist, the limits and the drifts.
    let (mut spread, mut f1, mut f2, mut twist, mut normal, mut reach) =
        (Wide::ZERO, Wide::ZERO, Wide::ZERO, Wide::ZERO, Wide::ZERO, Wide::ZERO);
    let (mut g1, mut g2) = (Wide::ZERO, Wide::ZERO);
    let mut offsets = [(Wide::ZERO, Wide::ZERO); MAX_POINTS];
    for ((q, &on), off) in points.iter().zip(has).zip(&mut offsets).take(used) {
        let f = flag(on);
        let (d1, d2) = ((part(&q.ra, 1) - part(&ca, 1)) * f, (part(&q.ra, 2) - part(&ca, 2)) * f);
        *off = (d1, d2);
        let [n, l1, l2] = q.lambda;
        let (l1, l2) = (l1 * f, l2 * f);
        spread = spread + d1 * d1 + d2 * d2;
        f1 = f1 + l1;
        f2 = f2 + l2;
        twist = twist + d1 * l2 - d2 * l1;
        normal = normal + n * f;
        reach = reach + n * f * (d1 * d1 + d2 * d2).sqrt();
        g1 = g1 + q.drift[1] * f;
        g2 = g2 + q.drift[2] * f;
    }
    let (g1, g2) = (g1 * share, g2 * share);
    // The twist's drift: the turn about the normal that best fits the points' drifts about the centre's.
    let spun = spread.gt(Wide::ZERO);
    let mut turn = Wide::ZERO;
    for ((q, &on), &(d1, d2)) in points.iter().zip(has).zip(&offsets).take(used) {
        let f = flag(on);
        turn = turn + (d1 * (q.drift[2] * f - g2 * f) - d2 * (q.drift[1] * f - g1 * f));
    }
    let turn = Wide::select(spun, turn.over(spread), Wide::ZERO);

    // The force at the centre, on the disk: its two rows' 2 × 2 effective inverse mass, cross term included.
    let row = |axes| {
        let (a, b) = (Arm::new(&ca, axes), Arm::new(&cb, axes));
        Row { j: axes.0, a, b, ia: a.response(&inv_inertia[0]), ib: b.response(&inv_inertia[1]) }
    };
    let (r1, r2) = (row(AXES[1]), row(AXES[2]));
    let (v1, v2) = (e.row_velocity(&r1) + g1 * fold, e.row_velocity(&r2) + g2 * fold);
    let k11 = e.ims + r1.a.dot(&r1.ia) + r1.b.dot(&r1.ib);
    let k22 = e.ims + r2.a.dot(&r2.ia) + r2.b.dot(&r2.ib);
    let k12 = r1.a.dot(&r2.ia) + r1.b.dot(&r2.ib);
    let det = k11 * k22 - k12 * k12;
    let limit = friction * normal;
    // Sticking, in every lane at once: `F − K⁻¹ v`; a lane whose answer leaves the disk is slid lane by lane.
    let solvable = live.and(det.gt(Wide::ZERO));
    let inv = Wide::select(solvable, one.over(det), Wide::ZERO);
    let (s1, s2) = (f1 - (k22 * v1 - k12 * v2) * inv, f2 - (k11 * v2 - k12 * v1) * inv);
    let outside = (s1 * s1 + s2 * s2).gt(limit * limit);
    let (mut n1, mut n2) = (Wide::select(solvable, s1, f1), Wide::select(solvable, s2, f2));
    let slide = flag(solvable.and(outside));
    if slide.lanes().iter().any(|&x| x > 0.0) {
        let (mut a, mut b) = (n1.lanes(), n2.lanes());
        for i in 0..LANES {
            if slide.lane(i) > 0.0
                && let (Some(x), Some(y)) = (a.get_mut(i), b.get_mut(i))
            {
                (*x, *y) = disk_block(
                    [f1.lane(i), f2.lane(i)],
                    [v1.lane(i), v2.lane(i)],
                    [k11.lane(i), k12.lane(i), k22.lane(i)],
                    limit.lane(i),
                );
            }
        }
        (n1, n2) = (Wide::new(a), Wide::new(b));
    }
    e.push(&r1, n1 - f1);
    e.push(&r2, n2 - f2);

    // The twist about the normal, within `μ Σ λ_n,i d_i`.
    let (ka, kb) = (inv_inertia[0].col(0), inv_inertia[1].col(0));
    let k = part(&ka, 0) + part(&kb, 0);
    let turning = spun.and(k.gt(Wide::ZERO));
    let speed = part(&e.wb, 0) - part(&e.wa, 0) + turn * fold;
    let bound = friction * reach;
    let wanted = twist - speed * Wide::select(turning, one.over(k), Wide::ZERO);
    let new_twist = Wide::select(turning, wanted.max(-bound).min(bound), twist);
    let dt = new_twist - twist;
    e.wa = e.wa - ka.scale(dt);
    e.wb = e.wb + kb.scale(dt);

    // Back onto the points.
    let per = Wide::select(spun, new_twist.over(spread), Wide::ZERO);
    for ((q, &on), &(d1, d2)) in points.iter_mut().zip(has).zip(&offsets).take(used) {
        q.lambda[1] = Wide::select(on, n1 * share - per * d2, q.lambda[1]);
        q.lambda[2] = Wide::select(on, n2 * share + per * d1, q.lambda[2]);
    }
}
