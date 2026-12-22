//! The chain's path over its running gear, for a link chain laid out at rest (`tracks.md` §2, §3.1).
//!
//! In the track's plane (`x` forward, `y` up) the pins of a taut chain run on the belt round circles: the sprocket's
//! pitch circle, and round the idler and each roller the circle its links' pins stand on when their rails touch its
//! tread. Between two circles the belt is their common outer tangent (the open belt of Budynas & Nisbett, *Shigley's
//! Mechanical Engineering Design*, 10th ed., 2015, §17-1); on the top run's spans it hangs under its own weight as a
//! shallow parabola whose sag grows with the span's square, `δ = w l² / (8 T)`, one tension `T` along the run (Meriam &
//! Kraige, *Statics*, 7th ed., 2012, §5/8). A chain of `N` rigid pitches fills the path with chords of its pitch, and
//! the tension that hangs just the slack it has in the top run closes it.

use core::f64::consts::TAU;

/// A circle the pins run round: its centre and radius, m, in the track's plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle {
    /// Its centre.
    pub centre: [f64; 2],
    /// Its radius.
    pub radius: f64,
}

/// A piece of the belt: an arc of a circle from an angle on through a turn, or a span between two points, hanging as the
/// parabola `y″ = bend` (none for a taut one).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Piece {
    Arc { circle: Circle, from: f64, turn: f64 },
    Span { ends: [[f64; 2]; 2], bend: f64 },
}

impl Piece {
    /// Its length, a hanging span's as its chord's.
    fn length(&self) -> f64 {
        match self {
            Self::Arc { circle, turn, .. } => circle.radius * turn,
            Self::Span { ends: [a, b], .. } => libm::hypot(b[0] - a[0], b[1] - a[1]),
        }
    }

    /// The point `s` metres along it.
    fn at(&self, s: f64) -> [f64; 2] {
        match *self {
            Self::Arc { circle, from, .. } => {
                circle.on(if circle.radius > 0.0 { from - s / circle.radius } else { from })
            }
            Self::Span { ends: [a, b], bend } => {
                let l = self.length();
                let u = if l > 0.0 { s / l } else { 0.0 };
                let run = b[0] - a[0];
                [a[0] + run * u, a[1] + (b[1] - a[1]) * u - 0.5 * bend * run * run * u * (1.0 - u)]
            }
        }
    }
}

impl Circle {
    /// Its point at `angle` from `x` towards `y`.
    fn on(&self, angle: f64) -> [f64; 2] {
        [self.centre[0] + self.radius * libm::cos(angle), self.centre[1] + self.radius * libm::sin(angle)]
    }
}

/// How near a full turn still counts as none: the bottom rollers stand level, and the belt passes them straight.
const LEVEL: f64 = 1e-6;

/// The outward normals' angles where a span leaves circle `a` and meets circle `b`, tangent to both. A taut belt has
/// one normal there, `n · (c₂ − c₁) = r₁ − r₂`, on the left of the way clockwise; one hanging as the parabola
/// `y″ = bend` between them leaves and arrives `bend L / 2` flatter and steeper than its chord.
fn tangents(a: &Circle, b: &Circle, bend: f64) -> Option<[f64; 2]> {
    let (dx, dy) = (b.centre[0] - a.centre[0], b.centre[1] - a.centre[1]);
    let far = libm::hypot(dx, dy);
    let lean = (a.radius - b.radius) / far;
    if !(far > 0.0 && lean.abs() < 1.0) {
        return None;
    }
    let taut = libm::atan2(dy, dx) + libm::acos(lean);
    let mut ends = [taut; 2];
    if bend > 0.0 {
        // The contact points move by a small share of the sag's slope, so this settles fast.
        for _ in 0..40 {
            let (p, q) = (a.on(ends[0]), b.on(ends[1]));
            let run = q[0] - p[0];
            let chord = (q[1] - p[1]) / run;
            ends = [chord - 0.5 * bend * run, chord + 0.5 * bend * run].map(|m| libm::atan(m) + 0.25 * TAU);
        }
    }
    ends.iter().all(|e| e.is_finite()).then_some(ends)
}

/// The belt round `circles`, taken clockwise (seen with `x` to the right and `y` up): from the sprocket over the top
/// to the idler, and back along the ground. The first `top` spans hang by `bend`.
fn belt(circles: &[Circle], top: usize, bend: f64) -> Option<Vec<Piece>> {
    let count = circles.len();
    let next = |i: usize| circles.get((i + 1) % count.max(1)).copied();
    let mut normals = Vec::with_capacity(count);
    for (i, a) in circles.iter().enumerate() {
        normals.push(tangents(a, &next(i)?, if i < top { bend } else { 0.0 })?);
    }
    let mut pieces = Vec::with_capacity(2 * count);
    for (i, a) in circles.iter().enumerate() {
        let [leaves, arrives] = *normals.get(i)?;
        let [_, meets] = *normals.get((i + count - 1) % count)?;
        let turn = (meets - leaves).rem_euclid(TAU);
        let turn = if turn > TAU - LEVEL { 0.0 } else { turn };
        // A circle the belt would have to bend back round is clear of it.
        if turn > 0.75 * TAU {
            return None;
        }
        pieces.push(Piece::Arc { circle: *a, from: meets, turn });
        let ends = [a.on(leaves), next(i)?.on(arrives)];
        pieces.push(Piece::Span { ends, bend: if i < top { bend } else { 0.0 } });
    }
    Some(pieces)
}

/// A belt's pieces and the place each ends at along it, m.
struct Path {
    pieces: Vec<(Piece, f64)>,
    length: f64,
}

impl Path {
    fn new(pieces: Vec<Piece>) -> Self {
        let mut length = 0.0;
        let pieces = pieces
            .into_iter()
            .map(|p| {
                length += p.length();
                (p, length)
            })
            .collect();
        Self { pieces, length }
    }

    /// The point `s` metres along it, round again past its end.
    fn at(&self, s: f64) -> [f64; 2] {
        let s = if s >= self.length { s - self.length } else { s };
        let piece = self.pieces.iter().find(|(_, end)| s < *end).or(self.pieces.last());
        piece.map_or([0.0; 2], |(p, end)| p.at(s - (end - p.length())))
    }

    /// The place of the next pin a chord of `pitch` on from the pin at `s`.
    fn next(&self, s: f64, pitch: f64) -> f64 {
        let from = self.at(s);
        let (mut lo, mut hi) = (s + 0.5 * pitch, s + 1.5 * pitch);
        for _ in 0..52 {
            let mid = 0.5 * (lo + hi);
            let to = self.at(mid);
            if libm::hypot(to[0] - from[0], to[1] - from[1]) < pitch { lo = mid } else { hi = mid }
        }
        0.5 * (lo + hi)
    }

    /// The places of `count` pins from `first`, and of the one after them.
    fn pins(&self, (first, count): (f64, u32), pitch: f64) -> (Vec<f64>, f64) {
        let mut at = first;
        let places = (0..count)
            .map(|_| {
                let here = at;
                at = self.next(at, pitch);
                here
            })
            .collect();
        (places, at)
    }
}

/// The pins of a chain of `count` links of `pitch` metres round `circles`, taken clockwise (seen with `x` forward and
/// `y` up) from the sprocket over the top to the idler and back along the ground, its first `top` spans hanging. The
/// first pin stands in the first of the sprocket's gullets past where the ground run comes up onto it, the gullets lying
/// at `seat[0]` radians from `x` towards `y` and every `seat[1]` on. Its links are chords of the pitch; the sag of the
/// hanging spans takes up its slack.
///
/// `None` where the circles do not make a belt (one inside another, or clear of it) or the chain is too short to go
/// round them.
#[must_use]
pub fn link_pins(circles: &[Circle], top: usize, (pitch, count): (f64, u32), seat: [f64; 2]) -> Option<Vec<[f64; 2]>> {
    if !(pitch > 0.0 && seat[0].is_finite() && seat[1] > 0.0) || count < 3 {
        return None;
    }
    // How far past its start the chain ends round the belt hanging by `bend`, and its pins.
    let laid = |bend: f64| -> Option<(f64, Vec<[f64; 2]>)> {
        let path = Path::new(belt(circles, top, bend)?);
        // The sprocket's arc is the first piece, run clockwise.
        let Some((Piece::Arc { circle, from, .. }, _)) = path.pieces.first() else { return None };
        let phase = circle.radius * (from - seat[0]).rem_euclid(seat[1]);
        let (places, end) = path.pins((phase, count), pitch);
        Some((end - phase - path.length, places.into_iter().map(|s| path.at(s)).collect()))
    };
    // A chain too long to hang by a slope of one at a span's ends is slacker than any is run.
    let far = |a: &Circle, b: &Circle| (b.centre[0] - a.centre[0]).abs();
    let widest = circles.iter().zip(circles.iter().skip(1)).take(top).map(|(a, b)| far(a, b)).fold(0.0, f64::max);
    let (mut lo, mut hi) = (0.0, 2.0 / widest);
    if !hi.is_finite() || laid(lo)?.0 < 0.0 || laid(hi)?.0 > 0.0 {
        return None;
    }
    for _ in 0..52 {
        let mid = 0.5 * (lo + hi);
        if laid(mid)?.0 > 0.0 { lo = mid } else { hi = mid }
    }
    laid(0.5 * (lo + hi)).map(|(_, pins)| pins)
}
