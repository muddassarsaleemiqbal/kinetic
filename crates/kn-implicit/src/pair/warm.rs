//! Warm starts: each new contact point takes the impulse of the last step's nearest point of the same pair.

use kn_math::DVec3;

use super::{PairContact, WARM_MATCH};
pub(super) fn seek_pair<'a>(old: &'a [PairContact], cursor: &mut usize, a: usize, b: usize) -> &'a [PairContact] {
    while let Some(c) = old.get(*cursor) {
        if (c.body_a, c.body_b) >= (a, b) {
            break;
        }
        *cursor += 1;
    }
    let start = *cursor;
    let mut end = start;
    while let Some(c) = old.get(end) {
        if c.body_a != a || c.body_b != b {
            break;
        }
        end += 1;
    }
    *cursor = end;
    old.get(start..end).unwrap_or(&[])
}

#[inline]
pub(super) fn warm_match_hint(
    old_pair: &[PairContact],
    hint: usize,
    point_b: DVec3,
    n: DVec3,
    t1: DVec3,
    t2: DVec3,
) -> [f64; 3] {
    if let Some(prev) = old_pair.get(hint)
        && (prev.point_b - point_b).length_squared() < 4e-6
    {
        if prev.normal == n && prev.t1 == t1 {
            return [prev.impulse[0].max(0.0), prev.impulse[1], prev.impulse[2]];
        }
        let imp = prev.normal * prev.impulse[0] + prev.t1 * prev.impulse[1] + prev.t2 * prev.impulse[2];
        return [imp.dot(n).max(0.0), imp.dot(t1), imp.dot(t2)];
    }
    warm_match(old_pair, point_b, n, t1, t2)
}

fn warm_match(old_pair: &[PairContact], point_b: DVec3, n: DVec3, t1: DVec3, t2: DVec3) -> [f64; 3] {
    let mut best = None;
    let mut best_d2 = WARM_MATCH * WARM_MATCH;
    for c in old_pair {
        let d2 = (c.point_b - point_b).length_squared();
        if d2 < best_d2 {
            best_d2 = d2;
            best = Some(*c);
        }
    }
    let Some(prev) = best else { return [0.0; 3] };
    let imp = prev.normal * prev.impulse[0] + prev.t1 * prev.impulse[1] + prev.t2 * prev.impulse[2];
    [imp.dot(n).max(0.0), imp.dot(t1), imp.dot(t2)]
}

pub(super) fn warm_lookup(
    old: &[PairContact],
    a: usize,
    b: usize,
    point_b: DVec3,
    n: DVec3,
    t1: DVec3,
    t2: DVec3,
) -> [f64; 3] {
    let start = old.partition_point(|c| (c.body_a, c.body_b) < (a, b));
    let mut end = start;
    while let Some(c) = old.get(end) {
        if c.body_a != a || c.body_b != b {
            break;
        }
        end += 1;
    }
    warm_match(old.get(start..end).unwrap_or(&[]), point_b, n, t1, t2)
}
