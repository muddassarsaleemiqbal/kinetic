//! A diamond crossing: two tracks that cross on the level (`rail.md` §6.2).
//!
//! Each rail of one track must let the other's flanges through, on both of the other's rails: four gaps on either track, `c / sin α` long for flangeways `c` wide at the angle
//! `α` the tracks meet at. With half a gauge `g` the outer two, the common crossings, are `g cot(α/2)` from the middle, one on each rail. The inner two, the obtuse ones, are `g tan(α/2)`
//! from it: nearly side by side in a flat diamond.
//!
//! **What leads a wheel over them** is a check rail beside the other rail, as at a turnout's frog, but here the other track's flangeways go through the check rails too. At a flat diamond's obtuse
//! crossings that leaves a stretch where neither the rail nor a check rail holds the wheelset, just before the nose: the unguided length that keeps fixed ones to 1 in 8 or so, and
//! has flatter ones built with rails that move. Nothing is written here for it. It is where the lines cross.

use kn_units::Meters;
use libm::sqrt;

use super::edge::{Edge, Frame};
use super::frog::{CONE, FLARES, HOLDS, between, dot};
use super::network::{CheckRail, Crossing, EdgeId, Network, Side};

/// The step the two tracks are first compared at, m.
const PITCH: f64 = 2.0;
/// Newton's steps to where two lines cross, how near is there, m, and the least sine of their angle: 2°.
const NEAREST: u32 = 30;
const THERE: f64 = 1e-9;
const FLATTEST: f64 = 0.035;
/// How far one track may stand over the other, m.
const LEVEL: f64 = 1e-3;
/// A wheel's radius, m, for how far it sinks into a gap no wing rail bridges.
const WHEEL: f64 = 0.46;

/// A line along an edge a distance to the side of its middle.
#[derive(Clone, Copy)]
struct Along<'a> {
    edge: &'a Edge,
    aside: f64,
}

impl Along<'_> {
    /// Its frame at `s`, there.
    fn at(&self, s: f64) -> Frame {
        let mut f = self.edge.frame(Meters::new(s));
        for (p, l) in f.position.iter_mut().zip(f.lateral) {
            *p += Meters::new(l * self.aside);
        }
        f
    }

    /// Where along it and along `other` the two cross, from near `from`.
    fn meets(&self, other: &Self, from: [f64; 2]) -> Option<[f64; 2]> {
        let [mut s, mut t] = from;
        for _ in 0..NEAREST {
            let (here, there) = (self.at(s), other.at(t));
            let gone = between(&here, &there);
            let c = dot(here.tangent, there.tangent);
            let sine = 1.0 - c * c;
            if sine < FLATTEST * FLATTEST {
                return None;
            }
            let (own, its) = (dot(gone, here.tangent), dot(gone, there.tangent));
            let (ds, dt) = ((own - c * its) / sine, (c * own - its) / sine);
            (s, t) = (s + ds, t + dt);
            if ds.abs().max(dt.abs()) < THERE {
                let apart = between(&self.at(s), &other.at(t));
                let on = |s: f64, e: &Edge| (0.0..=e.length().value()).contains(&s);
                let level = sqrt(dot(apart, apart)) < LEVEL;
                return (level && on(s, self.edge) && on(t, other.edge)).then_some([s, t]);
            }
        }
        None
    }
}

const SIDES: [(Side, f64); 2] = [(Side::Inner, 1.0), (Side::Outer, -1.0)];

/// One track of the two, and where they cross.
struct Track<'a> {
    id: EdgeId,
    edge: &'a Edge,
    half: f64,
}

/// A check rail's piece on edge `edge`, from and to these stations, each end cut square or not. `None` where nothing is left of it.
fn piece(edge: EdgeId, side: Side, c: f64, from: (f64, bool), to: (f64, bool)) -> Option<CheckRail> {
    (to.0 > from.0).then(|| CheckRail {
        edge,
        from: Meters::new(from.0),
        to: Meters::new(to.0),
        side,
        gap: Meters::new(c),
        flare: Meters::new(FLARES),
        square: [from.1, to.1],
    })
}

/// What `own` has of the crossing with `other`: its gaps and its check rails. `at`: where their middles cross.
fn lay(own: &Track<'_>, other: &Track<'_>, at: [f64; 2], c: f64) -> Option<(Vec<Crossing>, Vec<CheckRail>)> {
    // Where the other's flangeway beside its rail on `its` (a sign) crosses the line `aside` of this one.
    let through = |aside: f64, its: f64| {
        let line = Along { edge: own.edge, aside };
        let edge = |face: f64| line.meets(&Along { edge: other.edge, aside: its * face }, at).map(|m| m[0]);
        let (a, b) = (edge(other.half)?, edge(other.half - c)?);
        Some([a.min(b), a.max(b)])
    };
    let (mut gaps, mut checks) = (Vec::new(), Vec::new());
    for (side, sign) in SIDES {
        let whole = if side == Side::Inner { Side::Outer } else { Side::Inner };
        let mut spans = Vec::new();
        for (_, its) in SIDES {
            let [from, to] = through(sign * own.half, its)?;
            let sinks = (to - from) * (to - from) / (8.0 * WHEEL);
            let dip = Meters::new(sinks.min(c * CONE));
            gaps.push(Crossing { edge: own.id, from: Meters::new(from), to: Meters::new(to), side, dip });
            spans.push([from - HOLDS - FLARES, to + HOLDS + FLARES]);
        }
        // One check rail beside the other rail for both, where they are near.
        spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
        if let [first, second] = spans.as_slice()
            && second[0] <= first[1]
        {
            spans = vec![[first[0], first[1].max(second[1])]];
        }
        let mut cuts = Vec::new();
        for (_, its) in SIDES {
            cuts.push(through(-sign * (own.half - c), its)?);
        }
        cuts.sort_by(|a, b| a[0].total_cmp(&b[0]));
        for [start, end] in spans {
            let mut from = (start, false);
            for [a, b] in cuts.iter().copied().filter(|&[a, b]| b > start && a < end) {
                checks.extend(piece(own.id, whole, c, from, (a, true)));
                from = (b, true);
            }
            checks.extend(piece(own.id, whole, c, from, (end, false)));
        }
    }
    Some((gaps, checks))
}

impl Network {
    /// Lays the crossing of edges `a` and `b` where they meet on the level, its flangeways `flangeway` wide: each rail's gaps, and the check rails beside the others. False where they do not
    /// cross, or at less than 2°.
    pub fn diamond(&mut self, a: EdgeId, b: EdgeId, flangeway: Meters) -> bool {
        let Some(laid) = self.cross(a, b, flangeway.value()) else { return false };
        for (gaps, checks) in laid {
            gaps.into_iter().for_each(|g| self.crossing(g));
            checks.into_iter().for_each(|c| self.check_rail(c));
        }
        true
    }

    fn cross(&self, a: EdgeId, b: EdgeId, flangeway: f64) -> Option<[(Vec<Crossing>, Vec<CheckRail>); 2]> {
        let [first, second] = [self.edge(a)?, self.edge(b)?];
        // The nearest pair of a coarse look, to set out from.
        let stations = |e: &Edge| {
            let long = e.length().value();
            (0_u32..).map(|n| PITCH * f64::from(n)).take_while(move |s| *s <= long + PITCH).map(move |s| s.min(long))
        };
        let there: Vec<(f64, Frame)> = stations(second).map(|t| (t, second.frame(Meters::new(t)))).collect();
        let mut near = (f64::INFINITY, [0.0; 2]);
        for s in stations(first) {
            let here = first.frame(Meters::new(s));
            for (t, f) in &there {
                let gone = between(&here, f);
                let apart = dot(gone, gone);
                if apart < near.0 {
                    near = (apart, [s, *t]);
                }
            }
        }
        let middle = |edge| Along { edge, aside: 0.0 };
        let at = middle(first).meets(&middle(second), near.1)?;
        let half = |e: &Edge, s: f64| 0.5 * e.frame(Meters::new(s)).gauge.value();
        let one = Track { id: a, edge: first, half: half(first, at[0]) };
        let two = Track { id: b, edge: second, half: half(second, at[1]) };
        Some([lay(&one, &two, at, flangeway)?, lay(&two, &one, [at[1], at[0]], flangeway)?])
    }
}
