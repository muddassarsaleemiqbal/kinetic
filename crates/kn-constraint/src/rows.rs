//! Constraint rows: contacts, joint limits, joint friction, loop joints and ratio couplings, each a scalar
//! velocity constraint `J v` on up to three sides (a link's spatial velocity or a joint's coordinate rate).

use kn_math::{DQuat, DVec3};

use crate::Scene;
use crate::part::Islands;
use crate::solve::MAX_PUSH;
use crate::view::View;
use kn_articulation::JointEntry;
use kn_articulation::JointKind;
use kn_articulation::JointPlace;
use kn_articulation::{JointPos, Source};
use kn_body::Place;
use kn_body::Pose;
use kn_body::Sv;

/// One side of a row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Side {
    /// A static or sleeping body: no velocity, no response.
    Still,
    /// A link, with the row's direction as a spatial force about the link's reference point, and the body it acts
    /// on (one of a composite link's riders, or the link's own).
    Body { tree: usize, link: usize, j: Sv, body: usize },
    /// A joint's coordinates, with the row's direction as a generalized force.
    Dof { tree: usize, link: usize, j: DVec3 },
}

/// Whether a joint slips against its dry friction (`Kind::Bounded`).
///
/// Slipping, the friction is a steady force: it moves the joint half as far over the substep as the impulse it ends with
/// does, added at the free motion's end (`h Δq̇`). So the biased pass, which moves the positions, gives half of it and
/// the relaxing pass the rest, as with an external row at its cap or a spring's (`external.rs`). Given whole and left so,
/// a hinge breaking away from rest set off backwards, and a slipping one's angle drifted from its rate by `½ h M / I`
/// for good, the friction's work given back to the load (an arm of 63 kg·m² falling on 562 N·m strayed 0.0185 rad/s
/// from its rate, and gained 11 W). It was once given whole and the joint then taken over the substep's mean rate,
/// `½ h (q̇₀ + q̇₁)`, whatever else pushed it: that took back half of what a spring's row had moved it too, and the spring,
/// which found the joint further on than it had solved for, threw it back. A steering's rack with 150 N of friction, met by
/// its bar's stop at 2 m/s, had 126 times its energy two steps on (decisions §864).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Slid {
    /// It stood over the last substep, or is new: it holds with its whole friction until the block's answer says it gives.
    No,
    /// It slips.
    Now,
    /// It is on a tree that moves by its end rates (`Scene::mark_by_end_rate`), whose impulses move it whole.
    Whole,
}

/// What the row is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Kind {
    /// A contact's normal: `λ ≥ 0`, its separation from the anchors' current places along the step's fixed
    /// world normal (see `ContactPoint`): a round side's from its centre of curvature (`centre`, its body's
    /// coordinates) less its radius (`round`), a flat side's from its anchor. A normal on a lone body a rope holds,
    /// against a static or lone body (`tied`), is solved in its rope's block, not swept (`block.rs`).
    Normal {
        a: usize,
        b: usize,
        local_a: DVec3,
        local_b: DVec3,
        n: DVec3,
        round: [f64; 2],
        centre: [DVec3; 2],
        tied: bool,
        /// The fastest its overlap is pushed out, m/s: the slower of its two bodies' (`BodyEntry::push_out`).
        push: f64,
    },
    /// A contact's friction along the world direction `t`, bounded by `μ` times the normal row's impulse.
    Friction { normal: usize, mu: f64, t: DVec3 },
    /// A one-sided joint limit, `C ≥ 0`.
    Limit,
    /// Dry joint friction: `|λ| ≤ max`.
    Bounded { max: f64, slid: Slid },
    /// An equality (loop joint row, coupling): `C = 0`, rigid, with no spring: its position is projected exactly
    /// after each substep, so a gear holds its phase and a pin stays closed under any load.
    Equality,
    /// A rope's span (`ropes.rs`): one-sided, `λ ≥ 0`, an implicit spring-damper of the rope's stretch,
    /// `J v + β C / h + γ λ ≥ 0`, with `C` its free length minus its length.
    Rope {
        /// The position's share.
        beta: f64,
        /// The compliance, per N·s.
        gamma: f64,
        /// While the rope slips into this span over the rim at one of its ends (this span the tight side): the
        /// rate (m/s) it slides in, from the last tied solve (`block/tie.rs`); else 0.
        slide: f64,
        /// Where `C` stands (m) once the substep's projection of the loop joints has moved the span's ends, measured at
        /// them as points of their bodies (`ropes.rs`, `Part::rope_moves`); `None` until it has run, or where it moved
        /// neither end.
        reached: Option<f64>,
        /// Where `C` stood (m) at the substep's start: as built, less how far its sides on trees that hold forces had
        /// already moved along it in their free motion (`ropes.rs`, `Part::rope_target`); its damper reads its rate
        /// from here.
        start: f64,
    },
    /// An external row (`external.rs`).
    External {
        /// What it does.
        kind: kn_articulation::ExternalKind,
        /// Its position at the substep's start, so `c - start` is how far the free motion and its drift move it beyond
        /// `h J v` (0 where nothing but the solve acts): its true rate is `J v + (c - start) / h`.
        start: f64,
        /// Its rate at the substep's start that, with its rate at the free motion's end, averages to the free motion's
        /// travel along it (`Scene::free_motion`).
        was: f64,
        /// How far the free motion's travel along it went beyond the trapezoid on its true rates at the substep's start
        /// and the free motion's end: the free motion's curvature, a move its rates never carry (`series.rs`).
        curve: f64,
        /// Where the biased pass's move left it, `c + h J v` (`Scene::move_externals`), and once the positions are
        /// projected where they left it, read from its joints' coordinates (`Scene::measure_externals`) or by its bodies'
        /// own move in the projection ([`crate::part::Part::external_moves`]): the position a
        /// spring's force is read at while relaxing; `None` until the move.
        end: Option<f64>,
        /// What the biased pass's answer took a compliant row's spring to push with (`external.rs`, `spring_force`); `None`
        /// until the move.
        spring: Option<f64>,
        /// How fast an impulse along it alone sets its sides going, with their trees behind them, `J M⁻¹ Jᵀ`, as its block has it.
        gives: f64,
        /// Whether its rate turned round as the biased pass moved it, as a stiff spring's does that rings (`external.rs`,
        /// `ringing`).
        turns: bool,
        /// A bounded row held at its cap over the last substep (its load then its cap's), and so taken to be a steady
        /// force through this one (`external.rs`, `external_terms`).
        saturated: bool,
        /// Whether a compliant row's force is its mean over the substep (`ExternalEntry::mean`).
        mean: bool,
        /// Whether its sides move by their end rates, so the biased pass gives its whole impulse (`external.rs`,
        /// `Scene::moves_whole`).
        whole: bool,
        /// A series row's partner, by external index, whose force shares its friction ellipse (`series.rs`).
        partner: Option<usize>,
        /// A bounded or series row's Coulomb law on another row (`block/coulomb.rs`).
        coulomb: Option<kn_articulation::Coulomb>,
        /// Whether the projection holds it at `end` (`external.rs`, `holds_in_projection`): a rigid row on joints'
        /// coordinates alone that bound its sides in the biased pass, so the projection of the rows it shares a block
        /// with (a coupling, a stop) moves its joints together and not across it.
        hold: bool,
        /// Whether a series row's tread held over the move, so that its carcass bends with its sides' whole travel
        /// (`series::carry`), the projection's part of it too (`Scene::measure_externals`).
        stuck: bool,
    },
    /// A compliant coupling's row (`kn-articulation`, `Compliant`): `J v − target + Σ_s Γ_ts λ_s = 0`, always free,
    /// with the coupling's compliance `Γ = Y / h` over its rows (`compliance` is this row's own, `Γ_tt`; the others
    /// are read from the coupling where its block is solved, `block.rs`). Never projected. Its last impulse is held
    /// through the next free motion and starts its solve (`held.rs`), as a ratio coupling's is.
    Compliant {
        /// Its place among the coupling's rows.
        row: usize,
        /// `Γ_tt`, per N·s (or its row's units).
        compliance: f64,
        /// Its target rate.
        target: f64,
    },
}

/// Where the row's impulse is kept between substeps and steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// A contact point (its index in the contact set) and its axis: 0 the normal, 1 and 2 the friction directions.
    Contact {
        /// The point's index in the contact set.
        point: usize,
        /// 0 the normal, 1 and 2 the friction directions.
        axis: usize,
    },
    /// A loop joint's row.
    Loop {
        /// The joint.
        joint: usize,
        /// Its row: 3 linear, then up to 3 angular.
        row: usize,
    },
    /// A wall a loose pin or ball rests on, or its hold along its axis (`loose.rs`).
    Loose {
        /// The joint.
        joint: usize,
        /// Its row, the first of the joint's being 0.
        row: usize,
    },
    /// A joint limit.
    Limit {
        /// The joint.
        joint: usize,
        /// The upper limit (else the lower).
        upper: bool,
    },
    /// A joint's dry friction.
    JointFriction {
        /// The joint.
        joint: usize,
        /// The degree of freedom.
        dof: usize,
    },
    /// A ratio coupling, by index.
    Coupling(usize),
    /// A rope's span.
    Rope {
        /// The rope.
        rope: usize,
        /// Its span.
        segment: usize,
    },
    /// An external row, by index.
    External(usize),
}

/// One constraint row: its sides, what it is, where its impulse is kept, and its impulse.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Row {
    pub(crate) sides: [Side; 3],
    pub(crate) kind: Kind,
    pub(crate) owner: Owner,
    /// The row's position as `c + h J v` will put it after this substep's positions are integrated: its position
    /// when built (a contact's separation), plus the free motion's drift beyond `h J v` on a row touching a tree
    /// that holds forces (`drift.rs`).
    pub(crate) c: f64,
    /// The effective mass `1 / (J M⁻¹ Jᵀ)` (0 if nothing can move; `NaN` until a pass needs it, `prepare_row`).
    pub(crate) mass: f64,
    /// The share of `mass` that is its bodies' own inertia, not the joint springs' armature (1 where no spring moves
    /// with the row): a contact's softness is reckoned from it (`solve.rs`, `Soft::shared`).
    pub(crate) share: f64,
    /// For a row whose moving sides are all lone bodies (most contacts): each side's tree and its response to a
    /// unit impulse, `M⁻¹ Jᵀ`, so an impulse is applied without the tree's general propagation.
    pub(crate) fast: [Option<(usize, Sv)>; 2],
    pub(crate) lambda: f64,
    /// The part of the kept impulse that the free motion already applied, as a force held through it, on the
    /// trees that hold forces (`held.rs`): a loop joint's linear rows, a joint stop's and a coupling's.
    pub(crate) held: f64,
}

/// A row without the lone-body shortcut.
pub(crate) const NO_FAST: [Option<(usize, Sv)>; 2] = [None, None];

/// Contact rows' damping, over critical (Catto, "Solver2D", 2024; Box2D v3's default).
pub(crate) const CONTACT_DAMPING: f64 = 10.0;

/// A contact's natural frequency (Hz) in a substep of `h` seconds: the settings' `hertz` times `scale`, at most a
/// quarter of the substep's rate. A soft contact holds a load `F` on a body of mass `m` sagged by `F / (m ω²)`, so a
/// step split `k` ways for a body pressed far above its weight takes its contacts `k` times stiffer with the same
/// `h ω` a substep, as stable, and sags `k²` times less (decisions §125, #67).
pub(crate) fn contact_hertz(h: f64, hertz: f64, scale: f64) -> f64 {
    kn_math::det::min(hertz * scale, 0.25 / h)
}
/// A joint limit row is made when the joint is this close to its limit (rad or m).
const LIMIT_MARGIN: f64 = 0.1;

/// The share of its last impulses a contact starts a substep with where its two sides are held together by their own
/// joints ([`Scene::jointed_together`]).
///
/// Such a pair can be wedged (`solve/jammed.rs`): a normal and a friction that hold each other and nothing else. Nothing in
/// the rows says how large they are, so what they once came to stays; and as the links turn through a substep the old pair
/// no longer quite cancels, the solve answers with a larger one, and so on: 4 kN·s grew by a tenth a substep to 40 between
/// two links folded over a short third, and threw the 48 kg behind them at 40 m/s (seed 200328, #43). The solve is run to
/// its residual (`solve/contact.rs`, `SETTLED`), so what a contact truly bears does not hang on where it starts from; a
/// tenth forgotten a substep, what it does not bear fades.
const WEDGED: f64 = 0.9;

impl Scene<'_> {
    /// Whether joints hold two bodies in contact together: links of one tree, or a tree hung from the world and what is
    /// fixed in it.
    fn jointed_together(&self, a: usize, b: usize) -> bool {
        let tree = |body: usize| match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => Some(tree),
            _ => None,
        };
        match (tree(a), tree(b)) {
            (Some(x), Some(y)) => x == y,
            (Some(x), None) | (None, Some(x)) => self.trees.get(x).is_some_and(|t| !t.is_free()),
            (None, None) => false,
        }
    }

    /// The side of a row on `body` for a force `f` through world point `x` (and a moment `m`).
    pub(crate) fn body_side(&self, body: usize, f: DVec3, x: DVec3, m: DVec3) -> Side {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return Side::Still };
        let Some(t) = self.trees.get(tree) else { return Side::Still };
        if t.asleep {
            return Side::Still;
        }
        let at = t.links.get(link).map_or(DVec3::ZERO, |l| l.dyn_.at);
        Side::Body { tree, link, j: Sv::force_at(f, x - at) + Sv::new(m, DVec3::ZERO), body }
    }

    /// Whether bodies `a` and `b` are links of one tree with only fixed joints of the tree between them, or are each
    /// fixed rigidly to the world: one rigid body already, so a loop joint between them holds identically and its
    /// rows, all zero in the block's matrix, carry nothing. A welded lattice's members are such links: its tree's welds hold it rigid, and each weld that
    /// closes a loop of members cost its six rows' share of the block's matrix (an 8-bay jib's 384 rows, 1.5 ms of
    /// a 2.3 ms step) only to be dropped as dependent. Read from the tree as it stands, so a weld that breaks and
    /// splits the tree gives the loop its rows back.
    fn rigidly_joined(&self, a: usize, b: usize) -> bool {
        let place = |body: usize| match self.bodies.get(body).map(|x| x.place) {
            Some(Place::Link { tree, link }) => Some((tree, link)),
            _ => None,
        };
        let (Some((ta, la)), Some((tb, lb))) = (place(a), place(b)) else { return false };
        let (Some(t), Some(u)) = (self.trees.get(ta), self.trees.get(tb)) else { return false };
        t.rigidly_joined((ta, la), u, (tb, lb))
    }

    /// Clears the kept impulse of every loop joint whose two bodies are now one rigid part ([`Self::rigidly_joined`]):
    /// it has no rows, so nothing else would, and its load read the last impulse it carried for good, held as a
    /// force through every free motion (`held.rs`). A loop becomes rigid at run time when a new weld grafts a free
    /// body onto the tree the loop's other body is on (the round 9 review, finding 3).
    pub fn clear_rigid_loops(&mut self) {
        let rigid: Vec<usize> = (0..self.joints.len())
            .filter(|&ji| {
                self.joints.get(ji).is_some_and(|j| {
                    j.place == JointPlace::Loop && j.lambda_step != 0.0 && self.rigidly_joined(j.parent, j.child)
                })
            })
            .collect();
        for ji in rigid {
            if let Some(j) = self.joints.get_mut(ji) {
                j.lambda = [0.0; 6];
                j.lambda_step = 0.0;
                j.before = [0.0; 6];
            }
        }
    }

    /// Every row for this substep, warm-started from the kept impulses, each island's into its own buffer
    /// (`part.rs`) on the thread pool: the joints' limit and friction rows, the loop joints', the couplings' and the
    /// contacts', each in the order of their joints, couplings and pairs. The buffers are kept from substep to
    /// substep: growing new ones each time left the allocator holding every discarded block (macOS keeps freed large
    /// blocks resident), 1.4 GB for 1,000 boxes.
    pub(crate) fn build_rows(&self, islands: &mut Islands) {
        let Islands { parts, rows, sprung, .. } = islands;
        rows.truncate(parts.len());
        rows.resize_with(parts.len(), Vec::new);
        sprung.resize_with(parts.len(), Vec::new);
        crate::home::at_home(rows.iter_mut().zip(sprung).zip(parts.iter()), |((rows, sprung), m)| {
            rows.clear();
            // In an island that holds a coupling, a loop joint, a rope or a contact, every joint's stops can be reached
            // by what those rows do, not by its own free motion (see `joint_rows`): a row's impulse moves its trees'
            // joints through the trees' responses, and every joint a loop joint or a contact passes the push on to. A
            // screen that read each coupled tree's response alone (`reach.rs`, rounds 16 to 20) let a loop ball carry
            // an unread carriage 0.28 m in a step through a stop 0.12 m ahead (the round 20 review, finding 6); with
            // the rows given only to islands with a coupling, a 60 m/s strike on a carriage carried its looped
            // neighbour 0.125 m through a stop 0.11 m ahead (the round 21 review, finding 6). Each such stop's row is
            // speculative: it pushes nothing until the stop is reached.
            let coupled = !(m.couplings.is_empty()
                && m.loops.is_empty()
                && m.ropes.is_empty()
                && m.externals.is_empty()
                && m.pairs.is_empty());
            for &ji in &m.joints {
                self.joint_rows(ji, rows, coupled);
            }
            for &ji in &m.loops {
                self.loop_rows(ji, rows);
            }
            for &ci in &m.couplings {
                self.coupling_rows(ci, rows);
            }
            for &ri in &m.ropes {
                self.rope_rows(ri, rows);
            }
            for left in self.find_sprung(m, rows, sprung) {
                self.external_rows(left, rows);
            }
            for &pi in &m.pairs {
                self.contact_rows(pi, rows);
            }
            self.add_drift(rows);
        });
    }

    /// The contact rows of pair `pi`, one the packed solver leaves to this one (see `lone.rs`); a friction row names
    /// its normal row by its place in the island's rows.
    fn contact_rows(&self, pi: usize, rows: &mut Vec<Row>) {
        if let Some(pair) = self.contacts.pairs().get(pi) {
            let (a, b) = (pair.a, pair.b);
            // A contact of a packed body a general rope holds, against a static or packed body, is solved in the rope's
            // block (`Kind::Normal`'s `tied`); one against a general tree is swept, as before #104: the general tree's
            // loop joints can make it dependent across the block's equalities, which then cannot be reduced, and on
            // scene A's hook resting on its jib head's sheaves (pinned by loop joints) the block solved whole held a
            // self-stress across the sheaves' pins that opened a loop 2.4 mm.
            let tree_of = |body: usize| match self.bodies.get(body).map(|e| e.place) {
                Some(Place::Link { tree, .. }) => Some(tree),
                _ => None,
            };
            let held = |body: usize| tree_of(body).is_some_and(|t| self.lone.tree_tied(t));
            let general = |body: usize| tree_of(body).is_some_and(|t| !self.lone.tree_packed(t));
            let tied = held(a) && !general(b) || held(b) && !general(a);
            let cap = |body: usize| self.bodies.get(body).and_then(|e| e.push_out).unwrap_or(MAX_PUSH);
            let push = kn_math::det::min(cap(a), cap(b));
            for (k, p) in self.contacts.points_of(pair).iter().enumerate() {
                let point = pair.start() + k;
                let (local_a, local_b, n, round) = (p.local_a, p.local_b, p.normal, p.round);
                let kind =
                    Kind::Normal { a, b, local_a, local_b, n, round, centre: [p.centre_a, p.centre_b], tied, push };
                let (s, n, xa, xb) = self.separation(&kind);
                let normal = rows.len();
                // Both sides' rows act at one point (`kn_contact::shared_point`): at each side's own anchor, the
                // contact's depth apart along the normal, a friction impulse was a couple that turned the pair from
                // nothing, and a pair turning together read as slipping. A plate and a sphere welded to the cylinder
                // hinged to it, 0.95 mm into each other, spun up their free chain and gained 1.2 J of its 12 J in 43
                // steps (issue #43; `kn-physics` tests `a_chain_whose_links_two_apart_start_touching_keeps_its_energy`,
                // `free_rods_striking_each_other_get_no_turn_from_their_contact`). A round side's anchor is where it
                // touches now (`View::separation`), so toward one the point is that one. Between flat sides it moves
                // only along the normal: each keeps its anchor's place across it, the place its body touches (a point
                // midway between a sliding box's corner and the floor's mark left behind moved the floor's push on the
                // box). The normal rows read no part of their points along the normal; the rows' targets are the
                // anchors' own separation and slip.
                let share = kn_contact::shared_point(round);
                let (pa, pb) = if round == [0.0; 2] {
                    (xa + n * (s * share), xb - n * (s * (1.0 - share)))
                } else {
                    let p = xa + (xb - xa) * share;
                    (p, p)
                };
                let sides =
                    [self.body_side(a, -n, pa, DVec3::ZERO), self.body_side(b, n, pb, DVec3::ZERO), Side::Still];
                let owner = Owner::Contact { point, axis: 0 };
                let kept = if self.jointed_together(a, b) { WEDGED } else { 1.0 };
                let lambda = p.lambda_n * kept;
                let c = s + self.fit(a, b);
                rows.push(Row { sides, kind, owner, c, mass: 0.0, share: 1.0, fast: NO_FAST, lambda, held: 0.0 });
                for (axis, t) in kn_contact::tangents(n).into_iter().enumerate() {
                    let sides =
                        [self.body_side(a, -t, pa, DVec3::ZERO), self.body_side(b, t, pb, DVec3::ZERO), Side::Still];
                    let c = if round == [0.0; 2] { (xb - xa).dot(t) } else { self.round_slip(&sides) };
                    let owner = Owner::Contact { point, axis: axis + 1 };
                    let lambda = p.lambda_t.get(axis).copied().unwrap_or(0.0) * kept;
                    rows.push(Row {
                        sides,
                        kind: Kind::Friction { normal, mu: p.friction, t },
                        owner,
                        c,
                        mass: 0.0,
                        share: 1.0,
                        fast: NO_FAST,
                        lambda,
                        held: 0.0,
                    });
                }
            }
        }
    }

    /// A round contact's slip along a friction row over the free motion, on the sides of trees that hold forces: the
    /// contact's own velocity along it by the trapezoid rule, `½ h J (v_start + v_free)`, with `J v` read at the
    /// contact as it is now. A flat side's anchors measure the slip as their separation; a round side has no anchor that
    /// stays at the contact (its material point turns away as it rolls, its centre travels with the hub), so its slip
    /// is integrated. With the drift `−h J v_free` added (`drift.rs`), `c + h J v` is the slip over the whole substep,
    /// which the biased pass holds at zero: a rolling contact rolls, and a round side at rest on a slope stays (read from
    /// the velocity alone, a machine kept awake on its round sides crept 47 mm down a 20° slope in 10 s: the round 12
    /// review, risk 6). A side on a lone or still body has none: the packed solver's drift is added for it.
    ///
    /// The start velocity is the link's rigid motion about its centre of mass then, read about its centre now: the
    /// contact sits at the same lever from a round side's centre whatever the body's travel. Shifted as a spatial
    /// vector to where the centre had moved, it read a motion `U` common to both sides as slip, `½ h (ω × h U)·t`,
    /// 0.19 m/s of target for a ball spinning at 30 rad/s carried at 3 m/s (round 13 review, finding 7).
    fn round_slip(&self, sides: &[Side; 3]) -> f64 {
        let h = self.substep();
        sides
            .iter()
            .map(|s| match *s {
                Side::Body { tree, link, j, .. } if self.holds(tree) => self
                    .trees
                    .get(tree)
                    .and_then(|t| t.links.get(link))
                    .map_or(0.0, |l| 0.5 * h * (l.rk.v_start.dot(j) + l.v.dot(j))),
                _ => 0.0,
            })
            .sum()
    }

    /// Joint `ji`'s limit and dry-friction rows, if it is a tree joint. A stop's row is made when the joint is within
    /// [`LIMIT_MARGIN`] of it after its free motion (a step splits where a joint's own rate would turn it further,
    /// `kn-articulation`), when the stop holds an impulse, and always for a `coupled` joint, one in an island that
    /// holds a coupling, a loop joint, a rope or a contact: those move it by others' motion, which its own free motion
    /// does not show (a
    /// rotor at rest geared 1:1 to one at 57.6 rad/s turned 0.12 rad in a 240 Hz step, through a stop 0.11 rad off that
    /// had no row; the round 15 review, finding 5). A stop row far from its stop is a speculative inequality: it may
    /// close the gap within the substep, no more, and pushes nothing until it does.
    fn joint_rows(&self, ji: usize, rows: &mut Vec<Row>, coupled: bool) {
        let h = self.substep();
        if let Some(j) = self.joints.get(ji) {
            let JointPlace::Tree { tree, link } = j.place else { return };
            let Some(t) = self.trees.get(tree).filter(|t| !t.asleep) else { return };
            let Some(l) = t.links.get(link) else { return };
            let q = match l.q {
                JointPos::Angle(a) | JointPos::Travel(a) => Some(a),
                _ => None,
            };
            if let (Some(q), Some([lo, hi])) = (q, stops(j.desc.kind)) {
                for (upper, c) in [(false, q - lo), (true, hi - q)] {
                    let (at, held) = if upper { (4, j.held[1]) } else { (3, j.held[0]) };
                    let kept = j.lambda.get(at).copied().unwrap_or(0.0);
                    // A stop with a kept impulse has its row, which takes back the force held through the free
                    // motion (`held.rs`) and keeps the impulse current.
                    if c < LIMIT_MARGIN || kept != 0.0 || coupled {
                        rows.push(stop_row(ji, (tree, link), upper, c, held));
                    }
                }
            }
            let max = match j.desc.kind {
                JointKind::Slider { .. } => j.desc.friction.force.value(),
                // A bushing's losses are its dampers (`kn-articulation`, `Bushing`).
                JointKind::Bushing(_) => 0.0,
                _ => j.desc.friction.torque.value(),
            } * h;
            if max > 0.0 {
                for (dof, e) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate().take(j.desc.dofs()) {
                    let side = Side::Dof { tree, link, j: e };
                    let owner = Owner::JointFriction { joint: ji, dof };
                    rows.push(Row {
                        sides: [side, Side::Still, Side::Still],
                        kind: Kind::Bounded { max, slid: self.slid(ji, dof, &[side]) },
                        owner,
                        c: 0.0,
                        mass: 0.0,
                        share: 1.0,
                        fast: NO_FAST,
                        lambda: 0.0,
                        held: 0.0,
                    });
                }
            }
        }
    }

    /// The rows holding loop-closing joint `ji`: three for the anchors to meet, plus two (hinge) or three (fixed) to
    /// hold the frames' orientations, and its dry friction's.
    fn loop_rows(&self, ji: usize, rows: &mut Vec<Row>) {
        let h = self.substep();
        if let Some(j) = self.joints.get(ji) {
            if j.place != JointPlace::Loop || self.rigidly_joined(j.parent, j.child) {
                return;
            }
            let (pa, pb) = (self.pose_of(j.parent), self.pose_of(j.child));
            let fa = pa.compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
            let fb = pb.compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
            let (xa, xb) = (fa.position, fb.position);
            if j.desc.kind.clearance().is_some_and(|c| c.value() > 0.0) {
                self.loose_rows(ji, (fa, fb), rows);
            } else {
                let held = Self::held_loop(j);
                for (row, e) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate() {
                    let sides = [
                        self.body_side(j.parent, -e, xa, DVec3::ZERO),
                        self.body_side(j.child, e, xb, DVec3::ZERO),
                        Side::Still,
                    ];
                    let lambda = held.dot(e) * h;
                    let owner = Owner::Loop { joint: ji, row };
                    rows.push(Row {
                        sides,
                        kind: Kind::Equality,
                        owner,
                        c: (xb - xa).dot(e),
                        mass: 0.0,
                        share: 1.0,
                        fast: NO_FAST,
                        lambda,
                        held: lambda,
                    });
                }
            }
            let axes: Vec<(DVec3, f64)> = match j.desc.kind {
                JointKind::Fixed => {
                    let err = rotation_error(fa.rotation, fb.rotation);
                    [DVec3::X, DVec3::Y, DVec3::Z].into_iter().map(|e| (e, err.dot(e))).collect()
                }
                JointKind::Hinge { .. } | JointKind::Pin { .. } => {
                    let (ax, bx) = (fa.rotation * DVec3::X, fb.rotation * DVec3::X);
                    let err = ax.cross(bx);
                    let p1 = ax.any_orthonormal_vector();
                    [p1, ax.cross(p1)].into_iter().map(|e| (e, err.dot(e))).collect()
                }
                _ => Vec::new(),
            };
            for (k, (e, c)) in axes.into_iter().enumerate() {
                let sides = [
                    self.body_side(j.parent, DVec3::ZERO, xa, -e),
                    self.body_side(j.child, DVec3::ZERO, xb, e),
                    Side::Still,
                ];
                let lambda = j.lambda.get(3 + k).copied().unwrap_or(0.0);
                let owner = Owner::Loop { joint: ji, row: 3 + k };
                rows.push(Row {
                    sides,
                    kind: Kind::Equality,
                    owner,
                    c,
                    mass: 0.0,
                    share: 1.0,
                    fast: NO_FAST,
                    lambda,
                    held: 0.0,
                });
            }
            self.turning_rows(ji, (fa, fb), rows);
        }
    }

    /// Coupling `ci`'s row, or a compliant coupling's rows.
    fn coupling_rows(&self, ci: usize, rows: &mut Vec<Row>) {
        if let Some(c) = self.couplings.get(ci)
            && c.compliant.is_some()
        {
            self.compliant_rows(ci, rows);
        } else if let Some(c) = self.couplings.get(ci) {
            let mut sides = [Side::Still; 3];
            for (side, &(joint, ratio)) in sides.iter_mut().zip(&c.terms) {
                let Some((tree, link)) = self.joints.get(joint).and_then(moving) else { continue };
                if self.trees.get(tree).is_some_and(|t| !t.asleep) {
                    *side = Side::Dof { tree, link, j: DVec3::new(ratio, 0.0, 0.0) };
                }
            }
            // Every joint of it locked, it holds as it stood.
            if c.terms.iter().all(|t| self.joints.get(t.0).and_then(moving).is_none()) {
                return;
            }
            if let Some(error) = self.coupling_error(ci) {
                let owner = Owner::Coupling(ci);
                let held = c.lambda * (1.0 - c.let_go);
                rows.push(Row {
                    sides,
                    kind: Kind::Equality,
                    owner,
                    c: error,
                    mass: 0.0,
                    share: 1.0,
                    fast: NO_FAST,
                    lambda: held,
                    held,
                });
            }
        }
    }
}

impl Scene<'_> {
    /// Compliant coupling `ci`'s rows, one for each of its rows, each with its terms on their joints' coordinates; a
    /// term on a broken or locked joint or a sleeping tree moves nothing. A slack coupling (no rows) has none.
    fn compliant_rows(&self, ci: usize, rows: &mut Vec<Row>) {
        let Some(c) = self.couplings.get(ci) else { return };
        let Some(compliant) = c.compliant.as_deref() else { return };
        let h = self.substep();
        let n = compliant.rows.len();
        if h <= 0.0 {
            return;
        }
        for (t, terms) in compliant.rows.iter().enumerate() {
            let mut sides = [Side::Still; 3];
            for (side, &(place, coefficient)) in sides.iter_mut().zip(terms) {
                let joint = c.terms.get(place).map(|t| t.0);
                let Some((tree, link)) = joint.and_then(|j| self.joints.get(j)).and_then(moving) else { continue };
                if self.trees.get(tree).is_some_and(|t| !t.asleep) {
                    *side = Side::Dof { tree, link, j: DVec3::new(coefficient, 0.0, 0.0) };
                }
            }
            let compliance = compliant.admittance.get(t * n + t).copied().unwrap_or(0.0) / h;
            let target = compliant.targets.get(t).copied().unwrap_or(0.0);
            // Its last impulse, held through the free motion (`held.rs`), as a ratio coupling's is.
            let lambda = compliant.lambda.get(t).copied().unwrap_or(0.0);
            rows.push(Row {
                sides,
                kind: Kind::Compliant { row: t, compliance, target },
                owner: Owner::Coupling(ci),
                c: 0.0,
                mass: 0.0,
                share: 1.0,
                fast: NO_FAST,
                lambda,
                held: lambda,
            });
        }
    }
}

/// Joint `ji`'s stop row on link `link` of tree `tree`, its `upper` stop or its lower, the joint `c` inside it, with
/// its kept impulse `lambda`. The lower stop pushes along the coordinate, the upper against it.
pub(crate) fn stop_row(ji: usize, (tree, link): (usize, usize), upper: bool, c: f64, lambda: f64) -> Row {
    let sign = if upper { -1.0 } else { 1.0 };
    Row {
        sides: [Side::Dof { tree, link, j: DVec3::new(sign, 0.0, 0.0) }, Side::Still, Side::Still],
        kind: Kind::Limit,
        owner: Owner::Limit { joint: ji, upper },
        c,
        mass: 0.0,
        share: 1.0,
        fast: NO_FAST,
        lambda,
        held: lambda,
    }
}

/// A joint's place in its tree if it has a coordinate there to move: a weld, one locked where it stands (`kn-physics`,
/// `World::lock_joint`) among them, has none.
pub(crate) fn moving(j: &JointEntry) -> Option<(usize, usize)> {
    match j.place {
        JointPlace::Tree { tree, link } if j.desc.kind != JointKind::Fixed => Some((tree, link)),
        _ => None,
    }
}

/// A joint's stops, `[lower, upper]`, if it is a limited hinge or slider.
pub(crate) fn stops(kind: JointKind) -> Option<[f64; 2]> {
    match kind {
        JointKind::Hinge { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()]),
        JointKind::Slider { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()]),
        _ => None,
    }
}

/// The impulse sources of a row's sides on tree `tree`, scaled by `lambda`.
pub(crate) fn sources(sides: &[Side; 3], tree: usize, lambda: f64) -> ([Source; 3], usize) {
    let mut out = [Source::Joint(0, DVec3::ZERO); 3];
    let mut n = 0;
    for s in sides {
        let src = match *s {
            Side::Body { tree: t, link, j, .. } if t == tree => Source::Link(link, j * lambda),
            Side::Dof { tree: t, link, j } if t == tree => Source::Joint(link, j * lambda),
            _ => continue,
        };
        if let Some(slot) = out.get_mut(n) {
            *slot = src;
            n += 1;
        }
    }
    (out, n)
}

/// The distinct trees a row touches.
pub(crate) fn row_trees(row: &Row) -> [Option<usize>; 3] {
    let mut out = [None; 3];
    for (slot, s) in out.iter_mut().zip(&row.sides) {
        *slot = match *s {
            Side::Body { tree, .. } | Side::Dof { tree, .. } => Some(tree),
            Side::Still => None,
        };
    }
    let [first, mut second, mut third] = out;
    if second == first {
        second = None;
    }
    if third == first || third == second {
        third = None;
    }
    [first, second, third]
}

/// The rotation vector taking frame a to frame b (world axes), small-angle exact.
pub(super) fn rotation_error(a: DQuat, b: DQuat) -> DVec3 {
    kn_math::rotation_vector(b * a.inverse())
}
