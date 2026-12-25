//! Which constraints make a heap, and that every point of it comes back from the bundle it was laid out in.

use kn_body::Pose;
use kn_math::DVec3;

use super::{HEAP, STILL, Single};
use crate::lone::bundle::Head;

/// A row of bodies `from` to `to`, each on the ground by a contact of `points` points and against the next by one of two; `first` the first point's place.
fn row(heads: &mut Vec<Head>, (from, to): (u32, u32), points: usize, first: &mut usize) {
    let mut head = |a: u32, b: u32, count: usize| {
        let (bodies, still) = ([a, b], Pose::IDENTITY);
        heads.push(Head { a, b, bodies, still, first: *first, count, friction: 0.5, n: DVec3::Y });
        *first += count;
    };
    for i in from..to {
        head(STILL, i, points);
        if i + 1 < to {
            head(i, i + 1, 2);
        }
    }
}

/// Of three rows, the long loose one is a heap; the short one is not, nor the long one with a barred body, and their constraints are left in order.
#[test]
fn a_heap_is_loose_and_large_enough() {
    let (mut heads, mut first) = (Vec::new(), 0);
    let long = u32::try_from(HEAP).unwrap();
    row(&mut heads, (0, long), 4, &mut first);
    row(&mut heads, (long, long + 2), 4, &mut first);
    row(&mut heads, (long + 2, 2 * long + 2), 4, &mut first);
    let all: Vec<usize> = heads.iter().map(|h| h.first).collect();
    let bodies = usize::try_from(2 * long + 2).unwrap();
    let barred = bodies - 1;
    let mut single = Single::default();
    single.choose(&mut heads, (bodies, first), |i| i == barred, |_| false);
    let taken = 2 * HEAP - 1;
    assert_eq!(single.heads.iter().map(|h| h.first).collect::<Vec<_>>(), all[..taken]);
    assert_eq!(heads.iter().map(|h| h.first).collect::<Vec<_>>(), all[taken..]);
    assert!((0..bodies).all(|i| single.takes(i) == (i < HEAP)));
}

/// Each colour's constraints have no body twice but the still ones, and each point of the heap has a lane of its own, points of eight among the larger bundles.
#[test]
fn each_colour_has_a_body_once_and_each_point_a_lane() {
    let (mut heads, mut first) = (Vec::new(), 0);
    row(&mut heads, (0, 40), 4, &mut first);
    row(&mut heads, (40, 80), 8, &mut first);
    let mut single = Single::default();
    single.choose(&mut heads, (80, first), |_| false, |_| false);
    assert!(heads.is_empty() && !single.overflow);
    let bodies = |i: u32| single.heads.get(usize::try_from(i).ok()?).map(|h| [h.a, h.b]);
    for c in 0..single.few.colours.len() {
        let few = single.few.colours[c].0..single.few.colours[c].1;
        let many = single.many.colours[c].0..single.many.colours[c].1;
        let lanes = single.few.bundles[few].iter().flat_map(|b| b.heads);
        let lanes = lanes.chain(single.many.bundles[many].iter().flat_map(|b| b.heads));
        let mut seen: Vec<u32> = lanes.filter_map(bodies).flatten().filter(|&b| b != STILL).collect();
        let n = seen.len();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), n, "colour {c} has a body twice");
    }
    let mut slots = single.slots.clone();
    assert!(slots.iter().all(|&s| s != STILL));
    slots.sort_unstable();
    slots.dedup();
    assert_eq!(slots.len(), first);
}
