//! A rope's state: its nodes (start, rims, end), and for each straight span between two nodes its free length and
//! tension.
//!
//! A span's free length is the rope between its two tangent points, unstretched. It changes only as rope moves onto
//! or off a rim: a rim that turns carries the rope on it with its material (a drum turning pays out `r Δφ`), and a
//! tangent point that moves round its rim relative to the rim's material (a load swinging under a sheave) wraps rope
//! on or unwraps it. Both are read the same way, from where each tangent point lies in its rim's own frame, so a
//! span's free length plus the arcs on its two rims stays the rope it always was. The span's stretch is its length
//! minus its free length; its tension is `E A` times the stretch over the free length (`segment.rs`), solved as a
//! one-sided row: a rope pulls and never pushes.
//!
//! Only the spans' ends touch the bodies, so the rope adds a row a span to its machine's solve, wherever the rims
//! are, instead of a chain of links whose every impulse runs up the machine's tree (Servin, Lacoursière, Teichmann
//! and Nordfelth, "Hybrid, multiresolution wires with massless frictionless contacts", *IEEE TVCG* 17(7), 2011, take
//! the same view of a wire's contacts: nodes without mass where it touches, the wire between them straight).

use kn_body::Pose;
use kn_math::DVec3;

use crate::desc::{Anchor, Grip, RopeDesc};
use crate::spool::Spool;
use crate::tangent::{Circle, common, signed_angle};

mod clamp;
mod curve;
mod leave;
mod nodes;
mod weight;

pub use clamp::Clamp;
pub use leave::{Shared, lifted, passes_inside, share};
pub use nodes::{
    FORCED_FREE, Lump, MERGE_BEND, MERGE_RATIO, MOST_NODES, SPLIT_FREE, SPLIT_RATIO, accrete, given_back, merge_change,
    merge_parts, restore,
};

/// Where a node holds the rope, in its body's frame.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Place {
    /// A point the rope is made fast to.
    Point(DVec3),
    /// A rim.
    Rim {
        /// Its centre.
        centre: DVec3,
        /// Its unit axis.
        axis: DVec3,
        /// The rope's centreline radius on it, m.
        radius: f64,
        /// `1.0` or `-1.0`: which way the rope turns about the axis.
        sense: f64,
    },
    /// A mass node the rope owns (`nodes.rs`): a point body without rotation along a span, the rope through its
    /// centre, which carries its share of the rope's mass.
    Mass,
}

/// A node: a body, where on it the rope is held, how it grips, and where the rope's tangent points lay on it in its
/// frame when last read (`None` before the first reading).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Node<B> {
    /// The body.
    pub body: B,
    /// Where on it.
    pub place: Place,
    /// How the rope holds to it.
    pub grip: Grip,
    /// The radial direction (its frame) of the rope's arrival and departure tangent points when last read.
    last: [Option<DVec3>; 2],
    /// On a rim it slides over: `0` while it holds, `1` while it slips towards the span after, `-1` towards the
    /// span before (`capstan.rs`).
    pub slip: i8,
    /// On a rim it slides over: its capstan ratio `e^{μθ}` when last read.
    pub ratio: f64,
    /// The angle the rope wraps the rim (rad), kept through each reading's move of its two tangent points, so a
    /// rope wound once round wraps `2π` and more than a turn is counted whole. Never below zero.
    wrap: f64,
    /// How far its body had turned on its bearing when last read ([`Turned`]).
    #[serde(default)]
    turned: Option<Turned>,
    /// How far (rad) the tangent points have crossed past each other since the rope left the rim with no arc: rope
    /// that has lifted off the rim. A move that would grow the arc takes this back first, moving no rope.
    lift: f64,
    /// Whether the rope has left this rim (`leave.rs`): it is not on the rope's path, and the span before it runs
    /// straight on to the next rim the rope touches.
    off: bool,
}

/// How far a rim's body has turned on its bearing: where a rim turns by more than half a turn between two readings, its pose alone does not say by how much, and a light wheel of 14 mm
/// spun by a snatch at 17 m/s was read a whole turn short, its rope with it (fuzz seed 1000000026).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turned {
    /// Its angle on its bearing, rad, every whole turn counted.
    pub angle: f64,
    /// Its bearing's axis, world.
    pub axis: DVec3,
    /// How far it turns in a substep at the rate it turns now, rad.
    pub reach: f64,
}

impl<B> Node<B> {
    /// Whether the rope lies on it: always for its two ends; for a rim, until it leaves it (`leave.rs`).
    #[must_use]
    pub fn is_on(&self) -> bool {
        !self.off
    }
}

impl<B> Node<B> {
    /// The share of a tangent point's move, growing the rim's arc by `grows` (rad, negative to shrink it), that moves
    /// rope between the rim and the span beside it, the arc being `wrap` now. Growth first takes back rope that had
    /// lifted off; shrinking past no arc lifts the rope off the rim, moving none. A rim with no arc left gave up rope it
    /// did not have, and a rope raised off a sheave's top was made from nothing (the round 11 review, finding 3).
    fn rope_arc(&mut self, grows: f64, wrap: f64) -> f64 {
        if grows >= 0.0 {
            let back = kn_math::det::min(grows, self.lift);
            self.lift -= back;
            grows - back
        } else {
            let left = kn_math::det::max(wrap, 0.0);
            let off = kn_math::det::max(-grows - left, 0.0);
            self.lift += off;
            grows + off
        }
    }
}

/// A straight span's ends, world.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Span {
    /// Its end on the node before it.
    pub a: DVec3,
    /// Its end on the node after it.
    pub b: DVec3,
}

impl Span {
    /// Its length.
    #[must_use]
    pub fn length(&self) -> f64 {
        (self.b - self.a).length()
    }

    /// Its unit direction from `a` to `b`.
    #[must_use]
    pub fn direction(&self) -> DVec3 {
        (self.b - self.a).normalize_or(DVec3::NEG_Y)
    }
}

/// A straight span: its free length, its tension's kept impulse and the substep it was solved over, and its ends
/// when last read.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Segment {
    /// Its free (unstretched) length, m.
    pub free: f64,
    /// Its tension's impulse over the last substep, N·s.
    pub lambda: f64,
    /// That substep's length, s (0 before the first).
    pub lambda_step: f64,
    /// While the rope slips into this span over a rim at one of its ends (this span the tight side): the rate it
    /// slid in over that substep, m/s, from the solve (`capstan.rs`).
    pub slide: f64,
    /// Its ends when last read.
    pub span: Span,
}

impl Segment {
    /// Its tension, N.
    #[must_use]
    pub fn tension(&self) -> f64 {
        if self.lambda_step > 0.0 { self.lambda / self.lambda_step } else { 0.0 }
    }
}

/// The shortest a span's free length may become, m: a numerical guard that keeps the span's stiffness `E A / L₀`
/// finite, not a stop. A hook block hauled into its boom head is stopped by its contact with the head, and an
/// anti-two-block switch ([`TwoBlock`](crate::TwoBlock)) reads the span's length for the controls (#64).
const SHORTEST: f64 = 1e-3;

/// A rope over its nodes.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rope<B> {
    /// Start, rims, end.
    pub nodes: Vec<Node<B>>,
    /// One fewer than the nodes.
    pub segments: Vec<Segment>,
    /// The drum's rope, when it starts on a drum.
    pub spool: Option<Spool>,
    /// The rope's end made fast to its drum, once the drum has paid out all it held (`clamp.rs`).
    pub clamp: Option<Clamp>,
    /// `E A`, N.
    pub stiffness: f64,
    /// The Kelvin-Voigt retardation time, s.
    pub retardation: f64,
    /// Its mass a metre, kg/m.
    pub density: f64,
}

impl<B: Copy> Rope<B> {
    /// A rope from its description, laid along its path where its bodies stand (`pose`), at its laid tension.
    #[must_use]
    pub fn new(desc: &RopeDesc<B>, pose: impl Fn(B) -> Pose) -> Self {
        let (start, anchor) = desc.start;
        let mut nodes = Vec::with_capacity(desc.sheaves.len() + 2);
        let mut spool = None;
        let place = match anchor {
            Anchor::Point(p) => Place::Point(p),
            Anchor::Drum(d) => {
                spool = Some(Spool {
                    root: d.radius.value(),
                    width: d.width.value(),
                    diameter: desc.diameter.value(),
                    length: d.spooled.value(),
                });
                Place::Rim { centre: d.centre, axis: d.axis, radius: d.radius.value(), sense: d.sense.sign() }
            }
        };
        nodes.push(Node {
            body: start,
            place,
            grip: Grip::Turns,
            last: [None; 2],
            slip: 0,
            ratio: 1.0,
            wrap: 0.0,
            turned: None,
            lift: 0.0,
            off: false,
        });
        for &(body, s) in &desc.sheaves {
            let place = Place::Rim { centre: s.centre, axis: s.axis, radius: s.radius.value(), sense: s.sense.sign() };
            // The whole turns are added once the spans are read (below).
            let wrap = core::f64::consts::TAU * f64::from(s.turns);
            let grip = s.grip;
            nodes.push(Node {
                body,
                place,
                grip,
                last: [None; 2],
                slip: 0,
                ratio: 1.0,
                wrap,
                turned: None,
                lift: 0.0,
                off: false,
            });
        }
        nodes.push(Node {
            body: desc.end.0,
            place: Place::Point(desc.end.1),
            grip: Grip::Turns,
            last: [None; 2],
            slip: 0,
            ratio: 1.0,
            wrap: 0.0,
            turned: None,
            lift: 0.0,
            off: false,
        });
        let stiffness = desc.stiffness.value();
        let mut rope = Self {
            segments: vec![Segment::default(); nodes.len().saturating_sub(1)],
            nodes,
            spool,
            clamp: None,
            stiffness,
            retardation: desc.retardation.value(),
            density: desc.mass.value(),
        };
        let strain = if stiffness > 0.0 { desc.tension.value() / stiffness } else { 0.0 };
        rope.read(&pose, &|_| None);
        // Each rim's wrap: the arc from arrival to departure, plus its whole turns.
        for i in 1..rope.nodes.len().saturating_sub(1) {
            let arc = rope.arc(i, &pose);
            if let Some(n) = rope.nodes.get_mut(i) {
                n.wrap += arc;
            }
        }
        // Each span starts at its laid length and tension, its impulse kept as a second's of that tension so that the
        // first substep's warm start is it (`kn-constraint` rescales a kept impulse to its substep).
        for s in &mut rope.segments {
            s.free = kn_math::det::max(s.span.length() / (1.0 + strain), SHORTEST);
            s.lambda = desc.tension.value();
            s.lambda_step = 1.0;
        }
        rope
    }

    /// Node `i`'s rim in world coordinates (a drum's at its spool's present radius), if the rope lies on it: not a
    /// drum whose rope is held by its end (`clamp.rs`).
    fn circle(&self, i: usize, pose: &impl Fn(B) -> Pose) -> Option<Circle> {
        if i == 0 && self.clamp.is_some() {
            return None;
        }
        self.rim(i, pose)
    }

    /// Node `i`'s rim in world coordinates (a drum's at its spool's present radius), if it is a rim.
    fn rim(&self, i: usize, pose: &impl Fn(B) -> Pose) -> Option<Circle> {
        let node = self.nodes.get(i)?;
        let Place::Rim { centre, axis, radius, sense } = node.place else { return None };
        let p = pose(node.body);
        let radius = match (i, self.spool) {
            (0, Some(s)) => s.radius(),
            _ => radius,
        };
        Some(Circle { centre: p.transform_point(centre), axis: p.rotation * axis, radius, sense })
    }

    /// Node `i`'s point in world coordinates, if it is a point (or a drum's clamped end).
    fn point(&self, i: usize, pose: &impl Fn(B) -> Pose) -> Option<DVec3> {
        let node = self.nodes.get(i)?;
        if let (0, Some(c)) = (i, self.clamp) {
            return Some(pose(node.body).transform_point(c.at));
        }
        match node.place {
            Place::Point(p) => Some(pose(node.body).transform_point(p)),
            Place::Mass => Some(pose(node.body).position),
            Place::Rim { .. } => None,
        }
    }

    /// Whether segment `k` holds rope: it starts on a node the rope lies on. The segment after a rim the rope has
    /// left holds none, and the one before runs on past that rim (`leave.rs`).
    #[must_use]
    pub fn live(&self, k: usize) -> bool {
        k < self.segments.len() && self.nodes.get(k).is_some_and(Node::is_on)
    }

    /// The node live segment `k` ends on: the next the rope lies on.
    #[must_use]
    pub fn next_on(&self, k: usize) -> Option<usize> {
        (k + 1..self.nodes.len()).find(|&j| self.nodes.get(j).is_some_and(Node::is_on))
    }

    /// The live segment that arrives on node `i`: the one from the last node before it the rope lies on.
    #[must_use]
    pub fn arriving(&self, i: usize) -> Option<usize> {
        (0..i).rev().find(|&k| self.nodes.get(k).is_some_and(Node::is_on))
    }

    /// Segment `k`'s span where the bodies stand now (nothing for a segment that holds no rope).
    #[must_use]
    pub fn span(&self, k: usize, pose: &impl Fn(B) -> Pose) -> Span {
        let Some(j) = self.next_on(k).filter(|_| self.live(k)) else { return Span::default() };
        let (ca, cb) = (self.circle(k, pose), self.circle(j, pose));
        let (pa, pb) = (self.point(k, pose), self.point(j, pose));
        match (ca, cb, pa, pb) {
            (Some(a), Some(b), ..) => {
                let (a, b) = common(&a, &b);
                Span { a, b }
            }
            (Some(a), None, _, Some(b)) => Span { a: a.tangent(b, true), b },
            (None, Some(b), Some(a), _) => Span { a, b: b.tangent(a, false) },
            (None, None, Some(a), Some(b)) => Span { a, b },
            _ => Span::default(),
        }
    }

    /// Segment `k`'s position: its free length minus its length now, where the bodies stand (positive while
    /// slack).
    #[must_use]
    pub fn position(&self, k: usize, pose: &impl Fn(B) -> Pose) -> f64 {
        self.segments.get(k).map_or(0.0, |s| s.free - self.span(k, pose).length())
    }

    /// Reads the spans where the bodies stand now and moves rope between them and the rims: each tangent point's
    /// move round its rim relative to the rim's material since the last reading takes rope from the span on one
    /// side and gives it to the rim, or the drum's spool. Then the rims it has lifted off leave its path and those a
    /// span passes inside take it back (`leave.rs`), and the rims the rope slides on let it slip where its tensions
    /// pass their friction (`capstan.rs`).
    pub fn advance(&mut self, pose: impl Fn(B) -> Pose) {
        self.advance_turning(pose, |_| None);
    }

    /// [`Rope::advance`], with how far each rim's body has turned on its bearing, where it has one ([`Turned`]).
    pub fn advance_turning(&mut self, pose: impl Fn(B) -> Pose, turned: impl Fn(B) -> Option<Turned>) {
        self.read(&pose, &turned);
        self.leave_and_return(&pose);
        self.slip();
    }

    /// The spans' reading and the rope moved with the rims (see [`Rope::advance`]).
    fn read(&mut self, pose: &impl Fn(B) -> Pose, turned: &impl Fn(B) -> Option<Turned>) {
        let clamped = self.clamp.is_some();
        for k in 0..self.segments.len() {
            let span = self.span(k, pose);
            if let Some(s) = self.segments.get_mut(k) {
                s.span = span;
            }
        }
        for i in 0..self.nodes.len() {
            let Some(circle) = self.circle(i, pose) else { continue };
            let Some(node) = self.nodes.get(i).copied().filter(Node::is_on) else { continue };
            let Place::Rim { axis, sense, .. } = node.place else { continue };
            let inverse = pose(node.body).rotation.inverse();
            // Arrival (the span before) and departure (the span after).
            let before = self.arriving(i);
            let ends = [
                before.and_then(|k| self.segments.get(k)).map(|s| s.span.b),
                self.segments.get(i).filter(|_| self.live(i)).map(|s| s.span.a),
            ];
            // What the rim's own turning since the last reading moves its tangent points by on it, whole turns and all.
            let now = turned(node.body);
            let turning = now.zip(node.turned).map(|(now, then)| (now.angle - then.angle, now, then.reach));
            let turning = turning.filter(|(by, now, reach)| by.abs() <= 2.0 * (now.reach + reach));
            let whole = turning.map(|(by, now, _)| -by * now.axis.dot(circle.axis * circle.sense));
            if let Some(n) = self.nodes.get_mut(i) {
                n.turned = now;
            }
            let mut moves = [None; 2];
            for (side, (end, out)) in ends.into_iter().zip(&mut moves).enumerate() {
                let Some(end) = end else { continue };
                let radial = inverse * circle.radial(end);
                let moved = node.last.get(side).copied().flatten().map(|last| signed_angle(last, radial, axis * sense));
                if let Some(slot) = self.nodes.get_mut(i).and_then(|n| n.last.get_mut(side)) {
                    *slot = Some(radial);
                }
                let round =
                    whole.zip(moved).map_or(0.0, |(whole, moved)| ((whole - moved) / core::f64::consts::TAU).round());
                *out = moved.map(|moved| (moved + core::f64::consts::TAU * round, radial));
            }
            // The tangent point moved `moved` along the rope's travel, relative to the rim's material: rope
            // arriving onto the rim takes `r · moved` back into the span before it; rope departing leaves
            // `r · moved` more on the rim, out of the span after it. The arc changes by what the span gave: one
            // at its shortest gives no more, and the arc grew by the whole move, rope made from nothing (the round
            // 9 review, finding 8).
            let arc = |taken: f64| if circle.radius > 0.0 { taken / circle.radius } else { 0.0 };
            let mut grew = 0.0;
            if i == 0 {
                if let ([_, Some((moved, radial))], Some(spooled)) = (moves, self.spool.map(|s| s.length)) {
                    let rope = circle.radius * moved;
                    // The drum takes only what its span gives up (a span hauled to its shortest gives no more).
                    let paid = self.give(0, kn_math::det::min(-rope, spooled));
                    if let Some(spool) = self.spool.as_mut() {
                        spool.length -= paid;
                    }
                    // Turned on past its last rope, the drum holds the rope by its end (`clamp.rs`).
                    if -rope > paid && spooled - paid <= 0.0 {
                        self.clamp_end(radial, circle.radius, -rope - paid);
                    }
                }
            } else {
                // The arc grows by the departure point's move and shortens by the arrival point's; what both moved, the rim's own turning, passes straight through it, however short the arc is. Only
                // what the rope has on the rim, or takes back from lifting off it, changes the arc (`Node::rope_arc`), and what it lacks is shared by the two sides.
                let [came, went] = moves.map(|m| m.map_or(0.0, |(moved, _)| moved));
                let grows = went - came;
                let lacks = grows - self.nodes.get_mut(i).map_or(0.0, |n| n.rope_arc(grows, node.wrap));
                if moves.first().is_some_and(Option::is_some) {
                    let taken = self.give(before.unwrap_or(usize::MAX), circle.radius * (came + 0.5 * lacks));
                    grew -= arc(taken);
                }
                if moves.last().is_some_and(Option::is_some) {
                    let taken = self.give(i, -circle.radius * (went - 0.5 * lacks));
                    grew -= arc(taken);
                }
                // A span at its shortest gives the rim nothing, and the rim turning on gives the one on its other side no more than it has: the rope slides on it. What it gave beyond that comes
                // back (fuzz seed 1000004135: 63 mm of rope from nothing).
                for k in [Some(i), before].into_iter().flatten() {
                    let owes = -(node.wrap + grew);
                    if owes > 0.0 && grew < 0.0 {
                        grew -= arc(self.give(k, -circle.radius * owes));
                    }
                }
            }
            if let Some(n) = self.nodes.get_mut(i) {
                n.wrap += grew;
            }
        }
        self.follow_clamp(pose);
        // The span from a drum whose rope has just come to its end, or just wound on again, is read from where the
        // rope now leaves it: read from the rim, it counted as stretch the turn past the end that it paid nothing for.
        if self.clamp.is_some() != clamped {
            let span = self.span(0, pose);
            if let Some(s) = self.segments.first_mut() {
                s.span = span;
            }
        }
    }

    /// Lets `length` metres of rope off its drum into the span that leaves it, with the drum still: turns that sink between looser ones under them. What it let off.
    pub fn sink(&mut self, length: f64) -> f64 {
        let wound = self.spooled();
        let paid = self.give(0, length.clamp(0.0, wound));
        if let Some(spool) = self.spool.as_mut() {
            spool.length -= paid;
        }
        paid
    }

    /// Adds `length` to segment `k`'s free length, never below the shortest, and returns what it took: the rope
    /// its donor or recipient on the other side must lose or gain, so no rope is made or lost at the limit.
    pub(crate) fn give(&mut self, k: usize, length: f64) -> f64 {
        let Some(s) = self.segments.get_mut(k) else { return 0.0 };
        let taken = kn_math::det::max(length, SHORTEST - s.free);
        s.free += taken;
        taken
    }

    /// Segment `k`'s stiffness `E A / L₀`, N/m.
    #[must_use]
    pub fn spring(&self, k: usize) -> f64 {
        self.segments.get(k).map_or(0.0, |s| self.stiffness / s.free)
    }

    /// Segment `k`'s soft-constraint coefficients over a substep `h`: the position's share `β` and the compliance
    /// `γ` (per N·s of impulse) of an implicit spring-damper, `J v + β C / h + γ λ = 0` (Catto, "Soft constraints",
    /// GDC 2011: `β = h k / (c + h k)`, `γ = 1 / (h (c + h k))`, with the Kelvin-Voigt damping `c = τ k`).
    #[must_use]
    pub fn soft(&self, k: usize, h: f64) -> (f64, f64) {
        let spring = self.spring(k);
        let damping = self.retardation * spring;
        let total = h * spring + damping;
        if total <= 0.0 || h <= 0.0 {
            return (1.0, 0.0);
        }
        (h * spring / total, 1.0 / (h * total))
    }

    /// Forgets where the tangent points lay, the spans' impulses and a clamped end's last reading: a body of the rope
    /// was moved from outside, so its move is not rope moving on its rims. The free lengths stay.
    pub fn forget(&mut self) {
        for n in &mut self.nodes {
            (n.last, n.turned) = ([None; 2], None);
        }
        for s in &mut self.segments {
            s.lambda = 0.0;
            s.lambda_step = 0.0;
        }
        for n in &mut self.nodes {
            n.slip = 0;
        }
        if let Some(c) = self.clamp.as_mut() {
            c.rebase();
        }
    }

    /// Cuts the rope: it has no spans and acts on nothing (a body it ran over is gone).
    pub fn cut(&mut self) {
        self.nodes.clear();
        self.segments.clear();
    }

    /// Whether it touches body `b`.
    pub fn touches(&self, b: B) -> bool
    where
        B: PartialEq,
    {
        self.nodes.iter().any(|n| n.body == b)
    }

    /// The bodies at segment `k`'s two ends (none for a segment that holds no rope, [`Rope::live`]).
    #[must_use]
    pub fn ends(&self, k: usize) -> Option<(B, B)> {
        if !self.live(k) {
            return None;
        }
        Some((self.nodes.get(k)?.body, self.nodes.get(self.next_on(k)?)?.body))
    }

    /// The rope on the drum, m (0 for a rope made fast at its start).
    #[must_use]
    pub fn spooled(&self) -> f64 {
        self.spool.map_or(0.0, |s| s.length)
    }

    /// The rope between its ends, m, unstretched: the free lengths of the spans that hold rope and the arcs on the
    /// rims it lies on (not the rope wound on a drum).
    #[must_use]
    pub fn length(&self) -> f64 {
        let spans: f64 = self.segments.iter().enumerate().filter(|&(k, _)| self.live(k)).map(|(_, s)| s.free).sum();
        let arcs: f64 = (1..self.nodes.len().saturating_sub(1))
            .filter_map(|i| match self.nodes.get(i)?.place {
                Place::Rim { radius, .. } => Some(radius * self.wrap(i)),
                Place::Point(_) | Place::Mass => None,
            })
            .sum();
        spans + arcs
    }

    /// The angle (rad) the rope wraps node `i`'s rim, whole turns included, as of its last reading (never below 0:
    /// a rope that has come off its rim wraps nothing).
    #[must_use]
    pub fn wrap(&self, i: usize) -> f64 {
        self.nodes.get(i).map_or(0.0, |n| kn_math::det::max(n.wrap, 0.0))
    }

    /// The arc (rad, in `[0, 2π)`) between where the rope arrives on node `i`'s rim and where it leaves, from its
    /// last reading: its wrap less its whole turns.
    fn arc(&self, i: usize, pose: &impl Fn(B) -> Pose) -> f64 {
        let (Some(circle), Some(before), Some(after)) =
            (self.circle(i, pose), self.arriving(i).and_then(|k| self.segments.get(k)), self.segments.get(i))
        else {
            return 0.0;
        };
        circle.wrap(circle.radial(before.span.b), circle.radial(after.span.a))
    }
}

#[cfg(test)]
mod tests;
