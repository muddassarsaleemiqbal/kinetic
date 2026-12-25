//! Ropes over sheaves and drums (`kn-rope`): added, read and cut.
//!
//! A rope is a row a straight span in its machine's solve, one-sided and as stiff as the rope's `E A`, its spans'
//! free lengths moved with the rims it runs over: a winch's drum pays it out as it turns, a sheave turns with it, a
//! hook swinging under a sheave wraps and unwraps it. See `kn-constraint`'s `ropes.rs` for its rows.

use kn_math::DVec3;
use kn_units::{Meters, Newtons};

use super::{BodyId, JointError, RopeId, World};
use kn_body::Place;

/// A rope, its bodies named by [`BodyId`]: where it starts (a point or a drum), the sheaves it runs over, where it
/// ends, and the rope itself (`kn-rope`).
pub type RopeDesc = kn_rope::RopeDesc<BodyId>;

impl World {
    /// Adds a rope, laid along its path where its bodies stand now, at its laid tension.
    ///
    /// # Errors
    ///
    /// [`JointError::NoSuchBody`] when a body is not in this world, [`JointError::BothStatic`] when none of them
    /// moves, and [`JointError::BadRope`] for a rope or rim that is not finite and positive.
    pub fn add_rope(&mut self, desc: &RopeDesc) -> Result<RopeId, JointError> {
        let bodies: Vec<BodyId> = core::iter::once(desc.start.0)
            .chain(desc.sheaves.iter().map(|s| s.0))
            .chain(core::iter::once(desc.end.0))
            .collect();
        for b in &bodies {
            match self.bodies.get(self.at(*b)).map(|e| e.place) {
                None | Some(Place::Removed) => return Err(JointError::NoSuchBody),
                _ => {}
            }
        }
        if bodies.iter().all(|b| matches!(self.bodies.get(self.at(*b)).map(|e| e.place), Some(Place::Static(_)))) {
            return Err(JointError::BothStatic);
        }
        if !valid(desc) {
            return Err(JointError::BadRope);
        }
        let index = RopeDescIndex::from(desc);
        let rope = kn_rope::Rope::new(&index.0, |b| self.pose_of(b));
        for b in &bodies {
            if let Some(t) = self.tree_of(self.at(*b)).and_then(|t| self.trees.get_mut(t)) {
                t.asleep = false;
                t.still_time = 0.0;
                t.poked = true;
            }
        }
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.ropes.push(rope);
        Ok(RopeId(self.ropes.len() - 1))
    }

    /// Parts a rope, as one drawn past its strength does: it holds nothing any more, and what it held wakes. False for a rope already cut, or not in this world.
    pub fn part_rope(&mut self, rope: RopeId) -> bool {
        let Some(bodies) = self.ropes.get(rope.0).filter(|r| !r.segments.is_empty()).map(|r| {
            let mut bodies: Vec<usize> = r.nodes.iter().map(|n| n.body).collect();
            bodies.dedup();
            bodies
        }) else {
            return false;
        };
        self.cut_rope(rope.0);
        for b in bodies {
            if let Some(t) = self.tree_of(b).and_then(|t| self.trees.get_mut(t)) {
                (t.asleep, t.still_time, t.poked) = (false, 0.0, true);
            }
        }
        self.lone.resident = false;
        self.edits += 1;
        true
    }

    /// Lets a rope off its drum, the drum standing still, as turns do that sink between looser ones ([`kn_rope::Rope::sink`]); what it let off.
    pub fn sink_rope(&mut self, rope: RopeId, length: Meters) -> Meters {
        let off = self.ropes.get_mut(rope.0).filter(|r| !r.segments.is_empty()).map_or(0.0, |r| r.sink(length.value()));
        Meters::new(off)
    }

    /// Hangs each rope span's weight, half at each of its tangent points, on the awake bodies there for this step,
    /// as gravity acts through the free motion (`kn-rope`, `weight.rs`). A sleeping body's rope hangs in balance and
    /// wakes nothing: its weight is not added while it sleeps, and the rope's rows hold it as they hold its own.
    pub(super) fn hang_rope_weights(&mut self) {
        if self.ropes.iter().all(|r| r.density <= 0.0 || r.segments.is_empty()) {
            return;
        }
        let g = self.settings.gravity;
        let mut loads = Vec::new();
        for r in &self.ropes {
            r.weights(g, &mut loads);
        }
        for (body, point, force) in loads {
            let awake = self.tree_of(body).and_then(|t| self.trees.get(t)).is_some_and(|t| !t.asleep);
            if awake && self.load_link(body, force, point).is_some() {
                // The packed bodies' state no longer matches the trees.
                self.lone.resident = false;
            }
        }
    }

    /// A rope span's tension over the last substep, from the start's span (0) to the end's. A span is one of those the
    /// rope was made with, between its start, its sheaves and its end; of one hanging on mass nodes (`rope_nodes.rs`),
    /// the highest of its parts' tensions.
    #[must_use]
    pub fn rope_tension(&self, rope: RopeId, span: usize) -> Option<Newtons> {
        let r = self.ropes.get(rope.0)?;
        let most = r.design_segments(span)?.filter_map(|k| r.segments.get(k)).map(kn_rope::Segment::tension);
        Some(Newtons::new(most.fold(0.0, kn_math::det::max)))
    }

    /// A rope span's tension at its two ends over the last substep, from its start's end to its end's: they differ by
    /// the span's own weight, its mass a metre times the difference in height of its ends (`kn-rope`, `weight.rs`).
    #[must_use]
    pub fn rope_end_tensions(&self, rope: RopeId, span: usize) -> Option<[Newtons; 2]> {
        let r = self.ropes.get(rope.0)?;
        let (first, last) = parts(r, span)?;
        let g = self.settings.gravity;
        let ([top, _], [_, bottom]) = (r.end_tensions(first, g), r.end_tensions(last, g));
        Some([Newtons::new(top), Newtons::new(bottom)])
    }

    /// A rope span's ends (world) as last read: where it leaves one rim or point and meets the next.
    #[must_use]
    pub fn rope_span(&self, rope: RopeId, span: usize) -> Option<(DVec3, DVec3)> {
        let r = self.ropes.get(rope.0)?;
        let (first, last) = parts(r, span)?;
        Some((r.segments.get(first)?.span.a, r.segments.get(last)?.span.b))
    }

    /// A rope span's length between its ends as last read, stretched, along its mass nodes if it hangs on any: what an
    /// anti-two-block switch on the span reads ([`TwoBlock`](crate::TwoBlock)). `None` for a span that is not on the
    /// rope's path (`rope_on_sheave`).
    #[must_use]
    pub fn rope_span_length(&self, rope: RopeId, span: usize) -> Option<Meters> {
        let r = self.ropes.get(rope.0)?;
        let parts = r.design_segments(span)?;
        r.live(parts.start).then(|| {
            Meters::new(parts.filter(|&k| r.live(k)).filter_map(|k| r.segments.get(k)).map(|s| s.span.length()).sum())
        })
    }

    /// A rope span's free (unstretched) length, its parts' between its mass nodes added.
    #[must_use]
    pub fn rope_free_length(&self, rope: RopeId, span: usize) -> Option<Meters> {
        let r = self.ropes.get(rope.0)?;
        Some(Meters::new(r.design_segments(span)?.filter_map(|k| r.segments.get(k)).map(|s| s.free).sum()))
    }

    /// The points a rope's path runs through as last read, appended to `out`: each span's ends in turn, the tangent
    /// points on its rims and its mass nodes, for drawing it.
    pub fn rope_path(&self, rope: RopeId, out: &mut Vec<DVec3>) {
        let Some(r) = self.ropes.get(rope.0) else { return };
        for (k, s) in r.segments.iter().enumerate().filter(|&(k, _)| r.live(k)) {
            if k == 0 || out.last() != Some(&s.span.a) {
                out.push(s.span.a);
            }
            out.push(s.span.b);
        }
    }

    /// The line a rope lies on as last read, round its rims too, for drawing it (`kn_rope::Rope::curve`); empty once it
    /// is cut.
    #[must_use]
    pub fn rope_curve(&self, rope: RopeId) -> Vec<DVec3> {
        self.ropes.get(rope.0).map_or_else(Vec::new, |r| r.curve(|b| self.pose_of(b)))
    }

    /// The number of mass nodes a rope hangs on now (`rope_nodes.rs`).
    #[must_use]
    pub fn rope_mass_nodes(&self, rope: RopeId) -> usize {
        self.ropes.get(rope.0).map_or(0, kn_rope::Rope::mass_nodes)
    }

    /// Every rope, in the order they were added.
    pub fn ropes(&self) -> impl Iterator<Item = RopeId> + '_ {
        (0..self.ropes.len()).map(RopeId)
    }

    /// A rope's length between its ends, unstretched: its spans' free lengths and the arcs on the sheaves it lies on
    /// (not the rope wound on its drum).
    #[must_use]
    pub fn rope_length(&self, rope: RopeId) -> Option<Meters> {
        Some(Meters::new(self.ropes.get(rope.0)?.length()))
    }

    /// Whether a rope lies on its node `node` (0 its start, then its sheaves, then its end): a sheave it has lifted off
    /// leaves its path until a span passes inside it again (`kn-rope`, `leave.rs`), and the span after it then holds
    /// no rope, its tension and free length nothing.
    #[must_use]
    pub fn rope_on_sheave(&self, rope: RopeId, node: usize) -> Option<bool> {
        let r = self.ropes.get(rope.0)?;
        Some(r.nodes.get(r.design_node(node)?)?.is_on())
    }

    /// The number of a rope's spans (0 once it is cut): those it was made with, whatever mass nodes it hangs on.
    #[must_use]
    pub fn rope_spans(&self, rope: RopeId) -> usize {
        self.ropes.get(rope.0).map_or(0, kn_rope::Rope::design_spans)
    }

    /// The rope wound on a rope's drum (0 for a rope made fast at its start).
    #[must_use]
    pub fn rope_spooled(&self, rope: RopeId) -> Option<Meters> {
        Some(Meters::new(self.ropes.get(rope.0)?.spooled()))
    }
}

/// Design span `span`'s first segment and its last that holds rope (its first, if none does).
fn parts(r: &kn_rope::Rope<usize>, span: usize) -> Option<(usize, usize)> {
    let range = r.design_segments(span)?;
    let first = range.start;
    Some((first, range.rev().find(|&k| r.live(k)).unwrap_or(first)))
}

/// Whether a rope's numbers are finite and positive where they must be.
fn valid(desc: &RopeDesc) -> bool {
    let positive = |x: f64| x.is_finite() && x > 0.0;
    let axis = |a: DVec3| a.is_finite() && (a.length() - 1.0).abs() < 1e-6;
    let anchor = match desc.start.1 {
        kn_rope::Anchor::Point(p) => p.is_finite(),
        kn_rope::Anchor::Drum(d) => {
            d.centre.is_finite()
                && axis(d.axis)
                && positive(d.radius.value())
                && positive(d.width.value())
                && d.spooled.value().is_finite()
                && d.spooled.value() >= 0.0
        }
    };
    let sheaves = desc.sheaves.iter().all(|(_, s)| {
        let friction = match s.grip {
            kn_rope::Grip::Turns => true,
            kn_rope::Grip::Slides { friction } => friction.is_finite() && friction >= 0.0,
        };
        s.centre.is_finite() && axis(s.axis) && positive(s.radius.value()) && friction
    });
    anchor
        && sheaves
        && desc.end.1.is_finite()
        && positive(desc.diameter.value())
        && positive(desc.stiffness.value())
        && desc.mass.value().is_finite()
        && desc.mass.value() >= 0.0
        && desc.retardation.value().is_finite()
        && desc.retardation.value() >= 0.0
        && desc.tension.value().is_finite()
        && desc.tension.value() >= 0.0
}

/// A rope's description with its bodies by index.
struct RopeDescIndex(kn_rope::RopeDesc<usize>);

impl From<&RopeDesc> for RopeDescIndex {
    fn from(d: &RopeDesc) -> Self {
        Self(kn_rope::RopeDesc {
            start: (d.start.0.0, d.start.1),
            sheaves: d.sheaves.iter().map(|&(b, s)| (b.0, s)).collect(),
            end: (d.end.0.0, d.end.1),
            diameter: d.diameter,
            mass: d.mass,
            stiffness: d.stiffness,
            retardation: d.retardation,
            tension: d.tension,
        })
    }
}
