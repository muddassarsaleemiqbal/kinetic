//! A turnout's common crossing, laid where its two routes' rails meet (`rail.md` §6.2).
//!
//! Past its blades a turnout's routes part, and the near rail of each must cross the other's: at the nose of a frog, where
//! their centrelines stand a gauge apart. The wheels of either route pass through the other's rail there by a flangeway
//! `c` wide, so before the nose each rail is broken for as long as a gap that wide takes to cross it at the angle `α` the
//! routes meet at, `c / tan α`: some 0.4 m at 1:9. Across it a check rail beside each route's other rail holds the
//! wheelset away from the nose, its ends flared so that a flange's back meets it at a slant. The wheel over the gap sinks a
//! millimetre and is thrown up again: the knock of a train over points.

use kn_units::Meters;
use libm::sqrt;

use super::edge::{Edge, Frame};
use super::network::{CheckRail, Crossing, EdgeEnd, End, Network, Side, SwitchId};

/// How far a check rail holds the flangeway either side of the gap, and how far its ends flare beyond that, m: choices of
/// this design, a rail some 5 m long.
pub(super) const HOLDS: f64 = 1.0;
pub(super) const FLARES: f64 = 1.5;
/// The slope of a tread: the wing rail carries a wheel ever further out on it, by the flangeway in all, before the nose
/// takes it, and so lets it down by the flangeway times this.
pub(super) const CONE: f64 = 1.0 / 40.0;
/// The step the routes are followed in, m.
const PITCH: f64 = 0.5;
/// Halvings of a step, and Newton's steps to the nearest point of the other route.
const HALVINGS: u32 = 40;
const NEAREST: u32 = 8;

/// The station of `edge` a distance `s` from its end `end`.
fn station(edge: &Edge, end: End, s: f64) -> Meters {
    match end {
        End::Start => Meters::new(s),
        End::Finish => Meters::new(edge.length().value() - s),
    }
}

pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// From `a` to `b`, m.
pub(super) fn between(a: &Frame, b: &Frame) -> [f64; 3] {
    let ([ax, ay, az], [bx, by, bz]) = (a.position, b.position);
    [bx - ax, by - ay, bz - az].map(Meters::value)
}

/// Where along each route from the toe the other stands beside it, and how far.
struct Beside {
    along: [f64; 2],
    apart: f64,
    frames: [Frame; 2],
}

/// The point `s` along the route `b`, and the nearest to it on `a`.
fn beside((a, a_end): (&Edge, End), (b, b_end): (&Edge, End), s: f64) -> Beside {
    let there = b.frame(station(b, b_end, s));
    let away = if a_end == End::Start { 1.0 } else { -1.0 };
    let mut t = s;
    for _ in 0..NEAREST {
        let here = a.frame(station(a, a_end, t));
        t += away * dot(between(&here, &there), here.tangent);
    }
    let here = a.frame(station(a, a_end, t));
    let gone = between(&here, &there);
    Beside { along: [t, s], apart: sqrt(dot(gone, gone)), frames: [here, there] }
}

impl Network {
    /// Lays switch `id`'s frog where its routes' rails cross, its flangeways `flangeway` wide, and a check rail beside each
    /// route's other rail. False where the routes end before they stand a gauge apart, or there is no such switch.
    pub fn frog(&mut self, id: SwitchId, flangeway: Meters) -> bool {
        let Some(laid) = self.meet(id, flangeway.value()) else { return false };
        for (gap, check) in laid {
            self.crossing(gap);
            self.check_rail(check);
        }
        true
    }

    /// Each route's gap and check rail.
    fn meet(&self, id: SwitchId, flangeway: f64) -> Option<[(Crossing, CheckRail); 2]> {
        let switch = self.switch(id)?;
        let ends = [switch.normal, switch.reverse];
        let [a, b] = [self.edge(switch.normal.edge)?, self.edge(switch.reverse.edge)?];
        let at = |s: f64| beside((a, switch.normal.end), (b, switch.reverse.end), s);
        let gauge = |x: &Beside| x.frames.iter().map(|f| 0.5 * f.gauge.value()).sum::<f64>();
        let short = a.length().value().min(b.length().value());
        let mut far = 0.0;
        while {
            let x = at(far);
            x.apart < gauge(&x)
        } {
            far += PITCH;
            if far > short {
                return None;
            }
        }
        let mut near = far - PITCH;
        for _ in 0..HALVINGS {
            let middle = 0.5 * (near + far);
            let x = at(middle);
            if x.apart < gauge(&x) { near = middle } else { far = middle }
        }
        let nose = at(far);
        let [here, there] = nose.frames;
        let cosine = dot(here.tangent, there.tangent).abs().min(1.0);
        let throat = flangeway * cosine / sqrt(1.0 - cosine * cosine);
        if !throat.is_finite() || throat > far {
            return None;
        }
        let gone = between(&here, &there);
        let side = |towards: f64| if towards > 0.0 { [Side::Inner, Side::Outer] } else { [Side::Outer, Side::Inner] };
        let sides = [side(dot(gone, here.lateral)), side(-dot(gone, there.lateral))];
        let lay = |end: EdgeEnd, edge: &Edge, along: f64, [broken, whole]: [Side; 2]| {
            let span = |from: f64, to: f64| {
                let (p, q) = (station(edge, end.end, from), station(edge, end.end, to));
                (p.min(q), p.max(q))
            };
            let (from, to) = span(along - throat, along);
            let gap = Crossing { edge: end.edge, from, to, side: broken, dip: Meters::new(flangeway * CONE) };
            let past = HOLDS + FLARES;
            let (from, to) = span(along - throat - past, along + past);
            let flare = Meters::new(FLARES);
            (
                gap,
                CheckRail {
                    edge: end.edge,
                    from,
                    to,
                    side: whole,
                    gap: Meters::new(flangeway),
                    flare,
                    square: [false; 2],
                },
            )
        };
        let ([p, q], [first, second], [one, two]) = (ends, nose.along, sides);
        Some([lay(p, a, first, one), lay(q, b, second, two)])
    }
}
