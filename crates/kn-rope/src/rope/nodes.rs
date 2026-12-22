//! Mass nodes along a span (#104): point bodies without rotation that the rope owns, inserted where a span's own
//! weight would make it sag and taken out where it no longer does (Servin, Lacoursière, Teichmann and Nordfelth,
//! "Hybrid, multiresolution wires with massless frictional contacts", *IEEE TVCG* 17(7), 2011: a wire's mass lumped
//! on nodes between straight sub-spans, the nodes inserted and removed as the wire needs them).
//!
//! A span without nodes is straight, its weight hung half on each of its ends (`weight.rs`; §107): its mass moves
//! with its ends and has no motion of its own. Under a tension `T` its true shape is a catenary whose sag is
//! `d ≈ w g⊥ L² / (8 T)` (Irvine, *Cable Structures*, 1981, chapter 2: the parabola of a taut cable, `g⊥` the part of
//! gravity across the span), so its sag ratio `d / L` is an eighth of `w g⊥ L / T`. A span is split in two at its
//! chord's midpoint, a mass node there, while `ρ = w g⊥ L / (T + w |g| L)` passes [`SPLIT_RATIO`]: taut (`T ≫ w g L`)
//! that is the span's own weight across it over its tension, a sag of over 1.25 % of its length; slack (`T = 0`) it is
//! the sine of the span's tilt from plumb, so a slack span hangs unless it is within 5.7° of plumb, where its rope
//! would pile on whatever lies below (the nodes do not touch anything; their contacts are not modelled). The halves
//! are split again in later steps while they pass the same test, down to [`SPLIT_FREE`], so the nodes gather where
//! the rope sags most.
//!
//! **What a split keeps.** The free length is halved exactly, so the rope's length is kept to the last bit. The node
//! is placed on the chord, so no rim's tangent point moves. Its mass is `w L₀ / 2`, a quarter of the span's mass from
//! each end's share. A share held by a mass node moves with it; a share hung on any other end (a body, a rim) is a
//! weight without inertia (§107), which moves nothing and carries no momentum. The node takes its two quarters with
//! their momentum, so it moves at half the sum of its mass-node ends' velocities, and each neighbour that is a mass
//! node keeps its velocity as its share halves: the rope's momentum, as the solver moves it, is kept exactly, and its
//! kinetic energy changes by `w L₀ (|s_a v_a + s_b v_b|² / 2 − s_a |v_a|² − s_b |v_b|²) / 8 ≤ 0` (`s` 1 at a mass
//! node, 0 elsewhere): nothing at all with the ends together, never a gain. A span's first node, between two ends
//! that are not mass nodes, so starts still and the rope's tension brings it up to speed: the motion a rope without
//! nodes never gave its mass is not made up, which would gain the energy it never had.
//!
//! **What a merge keeps.** A mass node goes when both its neighbours are mass nodes, the span they would make would
//! not be split again (its ratio under [`MERGE_RATIO`], half the split's), the rope runs straight through it (it
//! stands off their chord by no more than such a span would sag, [`MERGE_BEND`]: the tension a step reads swings as
//! a rope whips, and a test on it alone merged and split nodes on alternate steps), and taking it out gains no energy ([`merge_change`]). Its mass goes to its neighbours as their share of the span they
//! now make, each taking its part with its momentum, as two bodies that stick: the rope's momentum is kept exactly.
//! Sticking loses the kinetic energy of the node's motion against its neighbours, and a sagging node is lower than
//! the chord it is merged into, so the merge lifts its mass while giving the rope's stretch back. What sticking lost
//! and the lift did not take is given back to the neighbours as motion of the one against the other across their
//! chord ([`given_back`], [`restore`]), the momentum still kept: a merge keeps the energy of the rope's motion and
//! weight exactly, its wave carried on, coarser, by the span that now stands for it, and loses only the stretch it
//! gives up. Where the change would be a gain (a node hanging still below its chord: at rest
//! under its own weight the noded span is at its energy's minimum, the straight span one of its shapes) the node
//! stays, so a span hanging still never loses its nodes; a plumb span, or one straightened, loses them as soon as
//! the lift is paid for.
//!
//! **A node pulled too tight.** Pulled by `T` over spans `l₁` and `l₂` a node of mass `m` swings across them at `ω² = T (1/l₁ + 1/l₂) / m`, which the rows, laid along the spans where
//! they stood, take a step late. A snatch on a light rope passes what a step resolves, `h ω = 1`, while the rope still whips, and no test above lets the node go: the node
//! flew off at kilometres a second (fuzz seed 1000000322). There the rope is as good as straight and its waves too fast to see, so the node goes, its motion with it.//!
//! **A node hauled into an end.** A drum winding in a noded span shortens the span from the drum to its first node.
//! At [`FORCED_FREE`] that node is merged into its neighbours whatever the energy, as the span could not shorten past
//! its floor (`SHORTEST`) and the drum would stall: its share on the drum's side then hangs there as a span's weight
//! does, the momentum of that share and the little energy of lifting it to the chord not kept.

use core::ops::Range;

use kn_body::Pose;
use kn_math::DVec3;

use super::{Node, Place, Rope, Segment, Span};
use crate::desc::Grip;

/// The sag ratio past which a span is split (see the module): a sag of an eighth of it, 1.25 % of the span.
pub const SPLIT_RATIO: f64 = 0.1;
/// The sag ratio under which two sub-spans may be merged: half the split's, so the two never alternate.
pub const MERGE_RATIO: f64 = 0.05;
/// The most a mass node may stand off the chord of its two spans, over the chord's length, to be merged: the sag of a
/// span at [`MERGE_RATIO`] (`d / L = ρ / 8`; see the module), so a node is merged only where its rope runs straight
/// through it, not while the rope whips or hangs about it whatever its tension reads.
pub const MERGE_BEND: f64 = MERGE_RATIO / 8.0;
/// The shortest span, m, that may be split: its halves are at least half a metre.
pub const SPLIT_FREE: f64 = 1.0;
/// The span between a rope's end or rim and its first mass node shorter than which, m, the node is merged whatever
/// the energy (see the module).
pub const FORCED_FREE: f64 = 0.25;
/// The most mass nodes a rope may have.
pub const MOST_NODES: usize = 64;

/// A lumped mass: where it stands, its velocity and its mass.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lump {
    /// Where it stands, world.
    pub at: DVec3,
    /// Its velocity, world.
    pub v: DVec3,
    /// Its mass, kg.
    pub mass: f64,
}

/// The change in energy, J, of merging mass node `n` into its two neighbours `a` and `b`, mass nodes both, across
/// spans of free lengths `frees` (`a` to `n`, `n` to `b`) of a rope of `stiffness` (`E A`) and `density` (kg/m),
/// under gravity `g`: the sum of [`merge_parts`].
#[must_use]
pub fn merge_change(a: Lump, n: Lump, b: Lump, frees: [f64; 2], stiffness: f64, density: f64, g: DVec3) -> f64 {
    let [moving, lifted, stretched] = merge_parts(a, n, b, frees, stiffness, density, g);
    moving + lifted + stretched
}

/// The parts of the change in energy, J, of merging mass node `n` into its neighbours ([`merge_change`]): each
/// neighbour takes its share of the span it now makes, `a` the half of `n`'s far span and `b` the half of its near
/// one, with that share's momentum, as bodies that stick. The parts are the change in their kinetic energy (never a
/// gain), in the weight's potential energy (a node below the chord is lifted onto it) and in the stretch's elastic
/// energy (never a gain: the straight span is no longer than the two it replaces, and its strain is their mean).
#[must_use]
pub fn merge_parts(a: Lump, n: Lump, b: Lump, frees: [f64; 2], stiffness: f64, density: f64, g: DVec3) -> [f64; 3] {
    let [f1, f2] = frees;
    let (da, db) = (0.5 * density * f2, 0.5 * density * f1);
    let kinetic = |m: f64, v: DVec3| 0.5 * m * v.length_squared();
    let stuck = |l: Lump, dm: f64| kinetic(l.mass + dm, accrete(l, dm, n.v)) - kinetic(l.mass, l.v);
    let moving = stuck(a, da) + stuck(b, db) - kinetic(n.mass, n.v);
    let lifted = -g.dot((a.at - n.at) * da + (b.at - n.at) * db);
    let elastic = |l: f64, free: f64| {
        let stretch = kn_math::det::max(l - free, 0.0);
        if free > 0.0 { 0.5 * stiffness / free * stretch * stretch } else { 0.0 }
    };
    let stretched = elastic((b.at - a.at).length(), f1 + f2)
        - elastic((n.at - a.at).length(), f1)
        - elastic((b.at - n.at).length(), f2);
    [moving, lifted, stretched]
}

/// The kinetic energy, J, a merge whose parts are `parts` ([`merge_parts`]) gives back to the neighbours
/// ([`restore`]): what sticking lost and lifting the node did not take, so that the motion and the weight together
/// keep their energy. The stretch the merge gives up is not made motion: the solver's soft rows hold a rope's
/// stretch as a damped spring (`τ`, `kn-constraint`, `ropes.rs`), not the store of energy the elastic formula reads,
/// and making motion of it set a rope damped hard whipping until it flew apart.
#[must_use]
pub fn given_back(parts: [f64; 3]) -> f64 {
    let [moving, lifted, _] = parts;
    kn_math::det::clamp(-(moving + lifted), 0.0, kn_math::det::max(-moving, 0.0))
}

/// The velocities of mass nodes `a` and `b` (as they stand and move) once `energy` J of kinetic energy is given back
/// to them, their momentum kept: as motion of the one against the other across the chord from `a` to `b` (which
/// stretches no rope at first order), in the direction they already move apart across it, else in `hint`'s across
/// it. With relative velocity `Δv = v_a − v_b`, reduced mass `μ`, and `s` along that direction `d`, the energy given
/// is `μ (Δv · d) s + μ s² / 2`, solved for `s ≥ 0`. Their velocities unchanged where neither gives a direction or
/// `energy` is not positive.
#[must_use]
pub fn restore(a: Lump, b: Lump, hint: DVec3, energy: f64) -> (DVec3, DVec3) {
    let total = a.mass + b.mass;
    if energy.is_nan() || energy <= 0.0 || a.mass <= 0.0 || b.mass <= 0.0 {
        return (a.v, b.v);
    }
    let u = (b.at - a.at).normalize_or_zero();
    let across = |x: DVec3| x - u * x.dot(u);
    let apart = across(a.v - b.v);
    let Some(d) = apart.try_normalize().or_else(|| across(hint).try_normalize()) else { return (a.v, b.v) };
    let mu = a.mass * b.mass / total;
    let r = apart.dot(d);
    let s = kn_math::det::sqrt(r * r + 2.0 * energy / mu) - r;
    (a.v + d * (s * b.mass / total), b.v - d * (s * a.mass / total))
}

/// The velocity of `l` once it has taken `dm` more mass moving at `v`, the momentum kept.
#[must_use]
pub fn accrete(l: Lump, dm: f64, v: DVec3) -> DVec3 {
    let total = l.mass + dm;
    if total > 0.0 { (l.v * l.mass + v * dm) / total } else { l.v }
}

impl<B: Copy> Rope<B> {
    /// Whether node `i` is a mass node.
    #[must_use]
    pub fn is_mass(&self, i: usize) -> bool {
        self.nodes.get(i).is_some_and(|n| n.place == Place::Mass)
    }

    /// The number of its mass nodes.
    #[must_use]
    pub fn mass_nodes(&self) -> usize {
        self.nodes.iter().filter(|n| n.place == Place::Mass).count()
    }

    /// Where design node `j` (0 its start, then its sheaves, then its end: the nodes it was made with) is among its
    /// nodes, mass nodes included.
    #[must_use]
    pub fn design_node(&self, j: usize) -> Option<usize> {
        self.nodes.iter().enumerate().filter(|(_, n)| n.place != Place::Mass).nth(j).map(|(i, _)| i)
    }

    /// The number of its design spans: one fewer than the nodes it was made with (0 once it is cut).
    #[must_use]
    pub fn design_spans(&self) -> usize {
        self.nodes.iter().filter(|n| n.place != Place::Mass).count().saturating_sub(1)
    }

    /// The segments design span `j` is made of: from its design node on to the next (one while it has no mass nodes).
    #[must_use]
    pub fn design_segments(&self, j: usize) -> Option<Range<usize>> {
        Some(self.design_node(j)?..self.design_node(j + 1)?)
    }

    /// Mass node `i`'s mass, kg: half of each of the spans either side of it (0 for any other node).
    #[must_use]
    pub fn node_mass(&self, i: usize) -> f64 {
        if !self.is_mass(i) {
            return 0.0;
        }
        0.5 * (self.arriving(i).map_or(0.0, |k| self.mass(k)) + self.mass(i))
    }

    /// Segment `k`'s sag ratio under gravity `g`, `w g⊥ L₀ / (T + w |g| L₀)`, as last read (see the module).
    #[must_use]
    pub fn sag_ratio(&self, k: usize, g: DVec3) -> f64 {
        let Some(s) = self.segments.get(k).filter(|_| self.live(k)) else { return 0.0 };
        ratio(s, self.density * s.free, g)
    }

    /// Whether segment `k` is to be split (see the module).
    #[must_use]
    pub fn wants_split(&self, k: usize, g: DVec3) -> bool {
        self.density > 0.0
            && self.mass_nodes() < MOST_NODES
            && self.segments.get(k).is_some_and(|s| s.free >= SPLIT_FREE)
            && self.sag_ratio(k, g) > SPLIT_RATIO
    }

    /// Where segment `k` would be split now: its span where the bodies stand (`pose`), and the node, at its chord's
    /// midpoint, of half the segment's mass, moving at half the sum of the velocities of its ends that are mass nodes
    /// (`velocity` of a body at a world point; see the module).
    #[must_use]
    pub fn split_at(
        &self,
        k: usize,
        pose: &impl Fn(B) -> Pose,
        velocity: impl Fn(B, DVec3) -> DVec3,
    ) -> Option<(Span, Lump)> {
        let (a, b) = self.ends(k)?;
        let j = self.next_on(k)?;
        let span = self.span(k, pose);
        let share = |i: usize, body: B, at: DVec3| if self.is_mass(i) { velocity(body, at) } else { DVec3::ZERO };
        let v = (share(k, a, span.a) + share(j, b, span.b)) * 0.5;
        Some((span, Lump { at: midpoint(span), v, mass: 0.5 * self.mass(k) }))
    }

    /// Splits segment `k`, whose span now is `span` ([`Rope::split_at`]), at mass node `body` on its chord's midpoint:
    /// the free length halved, both halves keeping its tension and slide. Returns the new node's index (`k + 1`).
    pub fn split(&mut self, k: usize, span: Span, body: B) -> Option<usize> {
        let whole = self.segments.get(k).copied().filter(|_| self.live(k))?;
        let mid = midpoint(span);
        let first = 0.5 * whole.free;
        let node = Node {
            body,
            place: Place::Mass,
            grip: Grip::Turns,
            last: [None; 2],
            slip: 0,
            ratio: 1.0,
            wrap: 0.0,
            turned: None,
            lift: 0.0,
            off: false,
        };
        if let Some(s) = self.segments.get_mut(k) {
            s.free = first;
            s.span = Span { a: span.a, b: mid };
        }
        self.nodes.insert(k + 1, node);
        self.segments.insert(k + 1, Segment { free: whole.free - first, span: Span { a: mid, b: span.b }, ..whole });
        Some(k + 1)
    }

    /// Takes mass node `i` off the rope: the span arriving on it runs on to the next node, its free length the two
    /// spans', its kept impulse their mean.
    pub fn merge(&mut self, i: usize) -> bool {
        if !self.is_mass(i) || i >= self.segments.len() {
            return false;
        }
        let (Some(p), Some(gone)) = (self.arriving(i), self.segments.get(i).copied()) else { return false };
        if let Some(s) = self.segments.get_mut(p) {
            s.free += gone.free;
            if s.lambda_step > 0.0 && gone.lambda_step == s.lambda_step {
                s.lambda = 0.5 * (s.lambda + gone.lambda);
            }
            if s.slide == 0.0 {
                s.slide = gone.slide;
            }
            s.span.b = gone.span.b;
        }
        self.nodes.remove(i);
        self.segments.remove(i);
        true
    }

    /// Mass node `i`'s two neighbours on the rope, `(before, after)`: the nodes its arriving span starts on and its
    /// departing span ends on.
    #[must_use]
    pub fn neighbours(&self, i: usize) -> Option<(usize, usize)> {
        Some((self.arriving(i)?, self.next_on(i)?))
    }

    /// Whether mass node `i` is to be merged whatever the energy: the span between it and an end or rim (a node that
    /// is not a mass node) is under [`FORCED_FREE`].
    #[must_use]
    pub fn forced_merge(&self, i: usize) -> bool {
        let Some((before, after)) = self.neighbours(i).filter(|_| self.is_mass(i)) else { return false };
        let short = |k: usize| self.segments.get(k).is_some_and(|s| s.free < FORCED_FREE);
        (!self.is_mass(before) && short(before)) || (!self.is_mass(after) && short(i))
    }

    /// Whether mass node `i` is pulled so tight that it would swing past what a substep of `h` seconds resolves (see the module).
    #[must_use]
    pub fn too_tight(&self, i: usize, h: f64) -> bool {
        let Some(p) = self.arriving(i).filter(|_| self.is_mass(i)) else { return false };
        let pull = |k: usize| {
            let s = self.segments.get(k).copied().unwrap_or_default();
            kn_math::det::max(s.tension(), 0.0) / kn_math::det::max(s.span.length(), FORCED_FREE)
        };
        (pull(p) + pull(i)) * h * h > self.node_mass(i)
    }

    /// The sag ratio of the span mass node `i`'s two spans would make merged, read from their ends as last read and
    /// the lower of their tensions; `None` for a node that is not a mass node.
    #[must_use]
    pub fn merged_ratio(&self, i: usize, g: DVec3) -> Option<f64> {
        let p = self.arriving(i).filter(|_| self.is_mass(i))?;
        let (first, second) = (self.segments.get(p)?, self.segments.get(i)?);
        let free = first.free + second.free;
        let lambda_step = 1.0;
        let lambda = kn_math::det::min(first.tension(), second.tension());
        let merged =
            Segment { free, lambda, lambda_step, slide: 0.0, span: Span { a: first.span.a, b: second.span.b } };
        Some(ratio(&merged, self.density * free, g))
    }

    /// How far mass node `i` stands off the chord of its two spans, as last read, over the chord's length; `None` for
    /// a node that is not a mass node.
    #[must_use]
    pub fn bend(&self, i: usize) -> Option<f64> {
        let p = self.arriving(i).filter(|_| self.is_mass(i))?;
        let (first, second) = (self.segments.get(p)?, self.segments.get(i)?);
        let chord = second.span.b - first.span.a;
        let length = chord.length();
        if length <= 0.0 {
            return None;
        }
        let off = first.span.b - first.span.a;
        let across = off - chord * (off.dot(chord) / (length * length));
        Some(across.length() / length)
    }
}

/// A segment's sag ratio, its mass `mass` (see the module).
fn ratio(s: &Segment, mass: f64, g: DVec3) -> f64 {
    let u = s.span.direction();
    let across = (g - u * g.dot(u)).length() * mass;
    let whole = kn_math::det::max(s.tension(), 0.0) + g.length() * mass;
    if whole > 0.0 { across / whole } else { 0.0 }
}

/// A span's chord's midpoint.
fn midpoint(span: Span) -> DVec3 {
    (span.a + span.b) * 0.5
}

#[cfg(test)]
mod tests;
