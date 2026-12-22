//! A closed free tree's momentum about its centre of mass, kept exactly through a substep (issue #91).
//!
//! A free tree that nothing outside acts on but uniform gravity keeps its momentum about its centre of mass, and its
//! centre moves as a thrown point: `L_c` constant, `P = P₀ + M g t`, `C = C₀ + P₀ t / M + ½ g t²` (Goldstein,
//! *Classical Mechanics*, 3rd ed., section 1.2). The substep does not keep them exactly. Its rows are solved at the free
//! motion's end, where their impulses are moment-free, but the positions then move on by `h Δv` and the projection
//! moves them again, so each link's momentum, held about its own moving centre (`momentum.rs`), changes the total by
//! `h Σ Δvᵢ × mᵢ vᵢ`; the gyroscopic term and the projection's turn change it again, and the free motion's
//! Runge-Kutta stages by their own error. A hinge striking its stop lost 3.1e-4 of it at the impact, a ball-jointed
//! triangle whose loop works 2.5e-8 a step (one substep).
//!
//! So a tree marked closed for the substep ([`Tree::closed`]: the constraint solver marks it, `kn-constraint`,
//! `closed.rs`) is given its invariants back from the substep's start ([`Tree::start`]) at the end of the momenta's
//! move: its links are moved alike to put its centre where the start's motion puts it, and the difference of the links'
//! held momenta from the start's `L_c` and `P` is added to them as the least rigid motion that carries it before they
//! are taken: the move, `(M + A) q̇ = Jᵀ p + A q̇₀` (`momentum.rs`), keeps a free tree's totals, its joints' impulses
//! and its springs' share being internal. A twist `μ` of the whole tree about its centre puts `(Iᵢ μ, mᵢ μ × dᵢ)` on
//! each link, `dᵢ` its centre from the tree's: the rigid turn whose angular momentum is `δL`, `μ = I_lock⁻¹ δL`, is the
//! change of the links' velocities least in kinetic energy that carries it (Lagrange's multiplier for `Σ mᵢ dᵢ × δvᵢ +
//! Iᵢ δωᵢ = δL`).
//!
//! A turn of the whole tree must not spin what nothing can spin: a rotor on a ball at its own centre keeps its own
//! angular momentum exactly (the ball's force has no moment about it), and a round body on a hinge through its centre
//! along its axis ([`Link::spins_on_its_axis`]) its spin about the axis. Round 19's rigid turn spun them (decisions
//! §35). So such a link, when nothing hangs from it, takes no share of the turn there: its inertia in `I_lock` and in its
//! own increment is `Iᵢ'`, zero for the ball's rotor and `Pᵢ Iᵢ Pᵢ` (`Pᵢ = 1 − aaᵀ`, `a` its axis) for the round body,
//! so neither its angular momentum about the ball nor its spin's (`a · Lᵢ`) changes, and the momenta's move, which gives
//! each such joint the rate its own momentum asks (`M q̇ = Jᵀ p`), keeps them.

use kn_body::{Pose, Sv};
use kn_math::{DMat3, DVec3};

use super::{JointKind, Link, Tree};

/// The most of a body's kinetic energy the turn that gives back its momentum may take (`Tree::close_momenta`). What the
/// substep loses is a little of the motion: 3.1e-4 of a hinge's momentum at its stop's impact, about 1e-7 of its energy
/// in the turn.
pub const TURN_SHARE: f64 = 1e-4;

/// A tree's mass, centre of mass, momentum and angular momentum about its centre, world.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Totals {
    /// Its mass, kg.
    pub mass: f64,
    /// Its centre of mass.
    pub centre: DVec3,
    /// Its momentum.
    pub linear: DVec3,
    /// Its angular momentum about its centre of mass.
    pub angular: DVec3,
}

impl Totals {
    /// The totals of links with the momenta `p` (each about its link's centre of mass, world).
    fn of(links: &[Link], p: impl Iterator<Item = Sv>) -> Option<Self> {
        let (mass, centre) = centre(links)?;
        let (linear, angular) = links.iter().zip(p).fold((DVec3::ZERO, DVec3::ZERO), |(lin, ang), (l, k)| {
            (lin + k.lin, ang + k.ang + (l.pose.position - centre).cross(k.lin))
        });
        Some(Self { mass, centre, linear, angular })
    }

    /// These and `other`'s together, about their common centre.
    #[must_use]
    pub fn with(self, other: Self) -> Self {
        let mass = self.mass + other.mass;
        if mass <= 0.0 {
            return self;
        }
        let centre = (self.centre * self.mass + other.centre * other.mass) / mass;
        let about = |t: &Self| t.angular + (t.centre - centre).cross(t.linear);
        Self { mass, centre, linear: self.linear + other.linear, angular: about(&self) + about(&other) }
    }

    /// Where the start's motion carries them over `h` under gravity `g`: the centre as a thrown point's, the momentum
    /// by the weight's impulse, the angular momentum about the centre unchanged.
    #[must_use]
    pub fn after(self, g: DVec3, h: f64) -> Self {
        Self {
            centre: self.centre + self.linear * (h / self.mass) + g * (0.5 * h * h),
            linear: self.linear + g * (self.mass * h),
            ..self
        }
    }
}

impl Tree {
    /// The totals of the tree's links as they stand and move. A lone body's velocity is its centre's where it stands,
    /// as the packed solver keeps it, whatever point its last free motion read it at.
    #[must_use]
    pub fn totals(&self) -> Option<Totals> {
        let lone = self.is_lone();
        let momentum =
            |l: &Link| if lone { l.central_inertia(l.pose.rotation).mul_motion(self.root_sv) } else { l.momentum() };
        Totals::of(&self.links, self.links.iter().map(momentum))
    }

    /// Its inertia about the world point `centre` turned as one, less what a turn does not spin (module documentation).
    #[must_use]
    pub fn turned_as_one(&self, centre: DVec3) -> DMat3 {
        let leaves = self.leaves();
        self.links.iter().zip(&leaves).fold(DMat3::ZERO, |s, (l, &leaf)| {
            let d = l.pose.position - centre;
            let own = if leaf { l.turned_inertia() } else { l.inertia_now() };
            s + own + (DMat3::IDENTITY * d.length_squared() - outer(d, d)) * l.mass
        })
    }

    /// Moves a free tree by `shift`, and adds to its motion the rigid one of `turn` about the world point `centre` and
    /// `slide` there, its joints' rates as they were but for what a turn does not spin, which keeps its own spin.
    pub fn move_as_one(&mut self, shift: DVec3, centre: DVec3, (turn, slide): (DVec3, DVec3), statics: &[Pose]) {
        let leaves = self.leaves();
        for (l, leaf) in self.links.iter_mut().zip(leaves) {
            l.pose.position += shift;
            let Some((_, d)) = l.joint.filter(|_| leaf) else { continue };
            if matches!(d.kind, JointKind::Ball) && d.anchor_child.length() <= 1e-9 {
                l.qd -= turn;
            } else if l.spins_on_its_axis() {
                l.qd.x -= turn.dot(l.pose.rotation * (d.frame_child * DVec3::X));
            }
        }
        let Some(root) = self.links.first().map(|l| l.pose.position) else { return };
        // The solved velocity: a packed body's root rates are its free motion's until the step's end.
        self.root_w = self.root_sv.ang + turn;
        self.root_v = self.root_sv.lin + slide + turn.cross(root - centre);
        self.sync_velocities(statics);
    }

    /// Keeps, at the substep's start, its totals as its links move ([`Tree::start`]); `None` for a tree that is not
    /// free.
    pub(crate) fn keep_start(&mut self) {
        self.start = if self.is_free() && !self.is_lone() {
            Totals::of(&self.links, self.links.iter().map(Link::momentum))
        } else {
            None
        };
    }

    /// Moves a closed tree's links alike to where the substep's start puts its centre over `h` under `g`, and adds to
    /// the links' momenta `p` the least rigid motion that gives them the start's totals (module documentation). Does
    /// nothing to a tree not marked closed, or one whose totals were not kept this substep.
    pub(crate) fn close_momenta(&mut self, p: &mut [Sv], g: DVec3, h: f64) {
        // Taken, so that a substep whose free motion did not keep them never reads another's.
        let Some(start) = self.start.take().filter(|_| self.closed && self.links.len() >= 2) else { return };
        let want = start.after(g, h);
        let Some((_, now)) = centre(&self.links) else { return };
        let shift = want.centre - now;
        if !shift.is_finite() {
            return;
        }
        for l in &mut self.links {
            l.pose.position += shift;
        }
        let Some(now) = Totals::of(&self.links, p.iter().copied()) else { return };
        let leaves = self.leaves();
        let own: Vec<DMat3> = self
            .links
            .iter()
            .zip(&leaves)
            .map(|(l, &leaf)| if leaf { l.turned_inertia() } else { l.inertia_now() })
            .collect();
        let lock = self.links.iter().zip(&own).fold(DMat3::ZERO, |s, (l, &i)| {
            let d = l.pose.position - now.centre;
            s + i + (DMat3::IDENTITY * d.length_squared() - outer(d, d)) * l.mass
        });
        let det = lock.determinant();
        let dl = want.angular - now.angular;
        let mut mu = if det.is_finite() && det > 0.0 { lock.inverse() * dl } else { DVec3::ZERO };
        // A turn that needs a kinetic energy of more than `TURN_SHARE` of the tree's is no rounding of its motion but
        // a lock near singular (a slender root whose spin about its axis is all a rotor's): it is not given.
        if 0.5 * mu.dot(dl) > TURN_SHARE * self.kinetic_energy() {
            mu = DVec3::ZERO;
        }
        let dv = (want.linear - now.linear) / now.mass;
        if !mu.is_finite() || !dv.is_finite() {
            return;
        }
        for ((k, l), i) in p.iter_mut().zip(&self.links).zip(&own) {
            let d = l.pose.position - now.centre;
            *k += Sv::new(*i * mu, (mu.cross(d) + dv) * l.mass);
        }
    }
}

impl Link {
    /// Its central inertia in world axes as it stands.
    fn inertia_now(&self) -> DMat3 {
        super::tree::world_inertia(self.pose.rotation, self.inertia)
    }

    /// Its central inertia's share in a turn of its whole tree, nothing hanging from it (module documentation): none of
    /// it on a ball at its own centre, none about its axis on a hinge it spins on, else all of it.
    fn turned_inertia(&self) -> DMat3 {
        let Some((_, d)) = self.joint else { return self.inertia_now() };
        let size = kn_math::det::max(d.anchor_child.length(), 1.0);
        if matches!(d.kind, JointKind::Ball) && d.anchor_child.length() <= 1e-9 * size {
            return DMat3::ZERO;
        }
        if self.spins_on_its_axis() {
            let a = self.pose.rotation * (d.frame_child * DVec3::X);
            let off = DMat3::IDENTITY - outer(a, a);
            return off * self.inertia_now() * off;
        }
        self.inertia_now()
    }
}

/// Links' mass and centre of mass; `None` without mass.
fn centre(links: &[Link]) -> Option<(f64, DVec3)> {
    let mass: f64 = links.iter().map(|l| l.mass).sum();
    if mass <= 0.0 || !mass.is_finite() {
        return None;
    }
    Some((mass, links.iter().fold(DVec3::ZERO, |s, l| s + l.pose.position * l.mass) / mass))
}

/// The outer product `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}
