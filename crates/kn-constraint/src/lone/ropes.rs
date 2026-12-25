//! Simple 2-body point-to-point ropes packed directly into the lone solver (`G-collapse` buckets).
//!
//! When a rope has a single straight span between two `Place::Point` anchors whose bodies are both packed lone
//! bodies (or static/asleep), it needs neither rims nor the general dense-block solver. Solving it inside the
//! packed solver's broadcast keeps `Scene::lone_alone()` true and eliminates all general-solver island/block
//! overhead and `lone_hand_out`/`lone_take_back` passes for the 80 hanging buckets of `G-collapse`.

use kn_body::{BodyEntry, Pose, Sv};
use kn_math::{DMat3, DVec3};
use kn_rope::{Place, Rope, Span};

use super::STILL;
use super::state::{BodyMass, BodyState, Swing};

/// Tiny diagonal regularisation matching `block.rs::REGULARISE`.
const REGULARISE: f64 = 1e-12;

/// One simple 2-body point-to-point rope solved in the packed solver.
#[derive(Clone, Debug)]
pub(crate) struct LoneRope {
    /// Index in `Scene::ropes`.
    pub(crate) rope_idx: usize,
    /// Packed body indices (`STILL` for a static/asleep side).
    pub(crate) a: u32,
    pub(crate) b: u32,
    /// World body indices (used for composite rider offsets and weld impulse readout).
    pub(crate) bodies: [u32; 2],
    /// Pose of a `STILL` side (unused when dynamic).
    pub(crate) still: [Pose; 2],
    /// Local anchor points in each body's own frame.
    pub(crate) local: [DVec3; 2],
    /// Unstretched span length, m.
    pub(crate) free: f64,
    /// Softness parameters `(beta, gamma)` for the current substep `h`.
    pub(crate) beta: f64,
    pub(crate) gamma: f64,
    /// Prepared substep span geometry and Jacobian terms.
    pub(crate) span: Span,
    pub(crate) u: DVec3,
    pub(crate) ra: DVec3,
    pub(crate) rb: DVec3,
    /// The rate its spring and its damper ask of its slack's: `(β c + δ) / h`, `c` its slack at the substep's start and `δ`
    /// how much of it the free motion gives beyond `h` times the ends' velocities.
    pub(crate) asks: f64,
    pub(crate) k: f64,
    pub(crate) ia_cross: DVec3,
    pub(crate) ib_cross: DVec3,
    pub(crate) im_a: f64,
    pub(crate) im_b: f64,
    /// Accumulated impulse over the current substep, N·s.
    pub(crate) lambda: f64,
}

impl LoneRope {
    /// Attempts to pack rope `ri` if it is a single point-to-point span between `Lone`/`Still` bodies (at least one
    /// `Lone`). Returns `None` if it has sheaves, a drum, or touches a general tree.
    pub(crate) fn try_pack(
        rope_idx: usize,
        rope: &Rope<usize>,
        role_of: impl Fn(usize) -> Option<(u32, Pose)>,
    ) -> Option<Self> {
        if rope.segments.len() != 1 || rope.nodes.len() != 2 {
            return None;
        }
        let (n0, n1) = (rope.nodes.first()?, rope.nodes.get(1)?);
        let (Place::Point(la), Place::Point(lb)) = (n0.place, n1.place) else { return None };
        let (a, pa) = role_of(n0.body)?;
        let (b, pb) = role_of(n1.body)?;
        if a == STILL && b == STILL {
            return None;
        }
        let seg = rope.segments.first()?;
        let body_a = u32::try_from(n0.body).ok()?;
        let body_b = u32::try_from(n1.body).ok()?;
        Some(Self {
            rope_idx,
            a,
            b,
            bodies: [body_a, body_b],
            still: [pa, pb],
            local: [la, lb],
            free: seg.free,
            beta: 1.0,
            gamma: 0.0,
            span: seg.span,
            u: DVec3::NEG_Y,
            ra: DVec3::ZERO,
            rb: DVec3::ZERO,
            asks: 0.0,
            k: 0.0,
            ia_cross: DVec3::ZERO,
            ib_cross: DVec3::ZERO,
            im_a: 0.0,
            im_b: 0.0,
            lambda: 0.0,
        })
    }

    /// Prepares geometry, effective mass, and applies the warm-start impulse for this substep.
    pub(crate) fn prepare_and_warm(
        &mut self,
        first: bool,
        h: f64,
        (mass, state): (&[BodyMass], &[BodyState]),
        (bodies, ropes): (&[BodyEntry], &[Rope<usize>]),
    ) {
        let side_pose = |packed: u32, still: Pose, body_id: u32| -> (Pose, Pose, f64, DMat3, Swing) {
            let moves = if packed == STILL { None } else { usize::try_from(packed).ok().and_then(|i| mass.get(i)) };
            let Some(m) = moves else { return (still, still, 0.0, DMat3::ZERO, Swing::NONE) };
            let link = m.start();
            let body_pose = if m.composite {
                usize::try_from(body_id).ok().and_then(|i| bodies.get(i)).map_or(link, |e| e.pose_in(link))
            } else {
                link
            };
            (link, body_pose, m.inv_mass(), m.inv_inertia(), m.swing(h))
        };

        let ([still_a, still_b], [body_a, body_b], [local_a, local_b]) = (self.still, self.bodies, self.local);
        let (link_a, pose_a, im_a, ii_a, swing_a) = side_pose(self.a, still_a, body_a);
        let (link_b, pose_b, im_b, ii_b, swing_b) = side_pose(self.b, still_b, body_b);
        let pa = pose_a.transform_point(local_a);
        let pb = pose_b.transform_point(local_b);
        self.span = Span { a: pa, b: pb };
        self.u = self.span.direction();
        self.ra = pa - link_a.position;
        self.rb = pb - link_b.position;
        self.im_a = im_a;
        self.im_b = im_b;
        let ca = self.ra.cross(self.u);
        let cb = self.rb.cross(-self.u);
        self.ia_cross = ii_a * ca;
        self.ib_cross = ii_b * cb;
        self.k = im_a + im_b + ca.dot(self.ia_cross) + cb.dot(self.ib_cross);

        if let Some(rope) = ropes.get(self.rope_idx) {
            (self.beta, self.gamma) = rope.soft(0, h);
            if first && let Some(seg) = rope.segments.first() {
                self.lambda = if seg.lambda_step > 0.0 { seg.lambda * h / seg.lambda_step } else { 0.0 };
            }
        }
        // The spring reads where the substep leaves the span and the damper how far that is from where it stood, the free
        // motion's drift in both, as the general solver's row does (`Part::rope_target`).
        let slack = self.free - self.span.length();
        let drift = self.u.dot(swing_a.at(self.ra) - swing_b.at(self.rb));
        self.asks = if h > 0.0 { (self.beta * slack + drift) / h } else { 0.0 };
        if self.lambda > 0.0 {
            self.push(state, self.lambda);
        }
    }

    /// One exact scalar active-set update matching `block.rs` `Kind::Rope`.
    pub(crate) fn solve(&mut self, state: &[BodyState]) {
        let diag = self.k * (1.0 + REGULARISE) + self.gamma;
        if diag <= 1e-18 {
            return;
        }
        let vel = |packed: u32, arm: DVec3| -> DVec3 {
            if packed == STILL {
                return DVec3::ZERO;
            }
            usize::try_from(packed)
                .ok()
                .and_then(|i| state.get(i))
                .map_or(DVec3::ZERO, |s| s.v.get() + s.w.get().cross(arm))
        };
        let v = self.u.dot(vel(self.a, self.ra)) - self.u.dot(vel(self.b, self.rb));
        let base = v + self.asks - self.k * self.lambda;
        let new = (-base / diag).max(0.0);
        let delta = new - self.lambda;
        if delta != 0.0 {
            self.push(state, delta);
            self.lambda = new;
        }
    }

    /// Spatial impulse on side `b_side` about the link's start centre of mass (for composite weld readout).
    pub(crate) fn spatial_impulse(&self, b_side: bool) -> Sv {
        if b_side {
            let f = -self.u * self.lambda;
            Sv::new(self.rb.cross(f), f)
        } else {
            let f = self.u * self.lambda;
            Sv::new(self.ra.cross(f), f)
        }
    }

    #[inline(always)]
    fn push(&self, state: &[BodyState], d: f64) {
        if self.a != STILL
            && let Some(s) = usize::try_from(self.a).ok().and_then(|i| state.get(i))
        {
            s.v.set(s.v.get() + self.u * (self.im_a * d));
            s.w.set(s.w.get() + self.ia_cross * d);
        }
        if self.b != STILL
            && let Some(s) = usize::try_from(self.b).ok().and_then(|i| state.get(i))
        {
            s.v.set(s.v.get() - self.u * (self.im_b * d));
            s.w.set(s.w.get() + self.ib_cross * d);
        }
    }
}
