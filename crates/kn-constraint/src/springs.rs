//! The springs and dampers on a tree's own joints that are solved within the tree (`solve/sprung.rs`), kept as a line of numbers
//! each instead of a row.
//!
//! A person is held up by thirty such springs, each on one coordinate of one joint. As rows ([`Row`]) they went through a
//! dozen passes a substep that all asked the same few questions of a thing that can stand on three bodies and be of seven
//! kinds, and a hundred people's came to two megabytes. What such a spring asks for hangs on its place, its
//! joint's rate and its bounds alone; here it keeps those. The numbers are `external.rs`'s own for a
//! [`ExternalKind::Compliant`] row that the substep can follow (decisions §1370).

use kn_articulation::{ExternalKind, ExternalSide, JointPos, Kept, Source, Tree};
use kn_math::DVec3;

use crate::Scene;
use crate::block::Terms;
use crate::external::{At, STIFF, dof_travel, external_terms};
use crate::part::{Members, Part};
use crate::roster::SPRUNG;
use crate::rows::{Kind, Row, Side, row_trees};
use crate::view::View;

/// The most contact rows beside such trees. People pressed together have some hundred points between forty pairs of limbs, of which
/// half push, and which half turns about from round to round (`near/stand.rs`): two or three of them took 25 to 40 ms a pass, four turns
/// of sweeps each, where their springs in blocks of their own, solved in turns with the contacts, take 5.
const CROWD: usize = 96;

/// A tree whose springs it answers with.
#[derive(Clone, Debug)]
pub(crate) struct Sprung {
    pub(crate) tree: usize,
    /// What it answers without its springs.
    pub(crate) plain: Kept,
    pub(crate) springs: Vec<Spring>,
    /// The other joint rows that stand on this tree alone, in order, which are in no block until a pass finds that they push.
    pub(crate) others: Vec<usize>,
}

/// One of its springs.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Spring {
    /// Its external row, and what that asks for.
    entry: usize,
    kind: ExternalKind,
    pub(crate) link: usize,
    pub(crate) j: DVec3,
    /// The bound it stands at: −1 its least, 1 its most, 0 neither.
    pub(crate) at: i8,
    pub(crate) lambda: f64,
    /// Its terms for the pass with its joint still: the joint's rate is added to `r`, and nothing else in them hangs on it.
    pub(crate) terms: Terms,
    /// How far it had moved from where it was set at the substep's start.
    moved: f64,
    place: At,
    /// How far it has moved now, once the biased pass has moved it.
    now: f64,
    /// The impulse held through the free motion.
    held: f64,
}

/// The terms of a spring that asks for nothing.
const STILL: Terms = Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 };

impl Spring {
    /// How fast its joint turns or slides along it on tree `t`, which has nothing pending.
    pub(crate) fn rate(&self, t: &Tree) -> f64 {
        t.links.get(self.link).map_or(0.0, |l| l.qd.dot(self.j))
    }

    /// What its last impulse gives beyond what the free motion had of it.
    pub(crate) fn warm(&self) -> Source {
        self.push(self.lambda - self.held)
    }

    /// The impulse `lambda` along it.
    pub(crate) fn push(&self, lambda: f64) -> Source {
        Source::Joint(self.link, self.j * lambda)
    }

    /// Its external row.
    pub(crate) const fn entry(&self) -> usize {
        self.entry
    }

    /// How far it has moved from where it was set.
    pub(crate) const fn went(&self) -> f64 {
        self.now
    }

    /// Where it was set.
    const fn set_at(&self) -> f64 {
        if let ExternalKind::Compliant { position, .. } = self.kind { position } else { 0.0 }
    }

    /// Its force's bounds.
    pub(crate) const fn bounds(&self) -> (f64, f64) {
        if let ExternalKind::Compliant { least, most, .. } = self.kind { (least, most) } else { (0.0, 0.0) }
    }

    /// Finds its terms for a pass, biased or `relaxing`.
    pub(crate) fn begin(&mut self, h: f64, relaxing: bool) {
        self.terms = external_terms(&self.kind, &self.place, self.lambda, h, 0.0, relaxing);
    }
}

impl Sprung {
    /// Whether joint row `row` stands on this tree alone.
    pub(crate) fn keeps(&self, row: usize) -> bool {
        self.others.binary_search(&row).is_ok()
    }

    /// The tree.
    pub(crate) const fn tree(&self) -> usize {
        self.tree
    }

    /// Moves each spring's place on to where the biased pass moves it on tree `t`, over a substep `h` (`external/moves.rs`).
    fn go_on(&mut self, t: &Tree, h: f64) {
        for s in &mut self.springs {
            let rate = (if h > 0.0 { (s.place.c - s.place.start) / h } else { 0.0 }) + s.rate(t);
            s.now = s.moved + h * rate;
        }
    }

    /// Reads each spring's place where the projection left its joint, and the force it has there.
    fn read_places(&mut self, t: &Tree) {
        for s in &mut self.springs {
            let at = s.set_at() + s.now;
            let along = |s: &Spring| {
                let l = t.links.get(s.link)?;
                match (l.q, l.rk.start?) {
                    (JointPos::Angle(q), JointPos::Angle(was)) | (JointPos::Travel(q), JointPos::Travel(was)) => {
                        Some(s.place.start + s.j.x * (q - was))
                    }
                    _ => None,
                }
            };
            let end = along(s);
            if let Some(end) = end {
                s.now = end - s.set_at();
            }
            if let ExternalKind::Compliant { stiffness, .. } = s.kind {
                s.place.spring = Some(-stiffness * end.unwrap_or(at));
            }
        }
    }
}

impl Scene<'_> {
    /// Finds the springs of an island's external rows that its trees are to answer with, and the external rows that are
    /// left, each with how fast an impulse along it sets it going if that was found, `rows` those of the island's joints, loops, couplings and ropes. Read straight after the free motion, whose articulated inertias
    /// and answers it keeps.
    pub(crate) fn find_sprung(&self, m: &Members, rows: &[Row], out: &mut Vec<Sprung>) -> Vec<(usize, f64)> {
        out.clear();
        let held = &self.lone.roster.sprung;
        let points = |p: &usize| self.contacts.pairs().get(*p).map_or(0, |p| self.contacts.points_of(p).len());
        if held.is_empty() || m.externals.len() < SPRUNG || 3 * m.pairs.iter().map(points).sum::<usize>() > CROWD {
            return m.externals.iter().map(|&ei| (ei, 0.0)).collect();
        }
        let h = self.substep();
        let mut found: Vec<(usize, usize, usize, DVec3)> = Vec::with_capacity(m.externals.len());
        // The trees something else than a stop, a spring or a push stands on: a loop joint, a coupling, a rope, a drive.
        let mut barred: Vec<usize> = Vec::new();
        for r in rows.iter().filter(|r| r.kind != Kind::Limit) {
            barred.extend(row_trees(r).into_iter().flatten());
        }
        let mut left = Vec::new();
        for &ei in &m.externals {
            let Some(e) = self.externals.get(ei) else { continue };
            let spring = matches!(e.kind, ExternalKind::Compliant { .. });
            let plain = spring && !e.mean && e.partner.is_none() && e.coulomb.is_none();
            // A muscle's, nearly all there are: on one joint's coordinates.
            let alone = match e.sides {
                [Some(side @ ExternalSide::Dof { .. }), None, None] if plain => Some(self.external_side(&side)),
                _ => None,
            };
            if let Some(Side::Dof { tree, link, j }) = alone {
                found.push((tree, ei, link, j));
                continue;
            }
            let sides = self.external_sides(ei);
            left.push((ei, 0.0));
            if !spring {
                barred.extend(sides.iter().filter_map(|s| match *s {
                    Side::Body { tree, .. } | Side::Dof { tree, .. } => Some(tree),
                    Side::Still => None,
                }));
            }
        }
        found.sort_by_key(|f| f.0);
        for same in found.chunk_by(|a, b| a.0 == b.0) {
            let Some(&(tree, ..)) = same.first() else { continue };
            let on = self.trees.get(tree).filter(|t| {
                same.len() >= SPRUNG
                    && !barred.contains(&tree)
                    && self.holds(tree)
                    && t.takes_springs()
                    && self.lone.end_trees.binary_search(&tree).is_err()
            });
            let Some(t) = on else {
                left.extend(same.iter().map(|f| (f.1, 0.0)));
                continue;
            };
            let mut answer = (usize::MAX, kn_math::DMat3::ZERO);
            let mut springs = Vec::with_capacity(same.len());
            for &(_, ei, link, j) in same {
                if answer.0 != link {
                    answer = (link, t.joint_answer(link));
                }
                let gives = j.dot(answer.1 * j);
                match self.spring((ei, tree, link, j), gives, h) {
                    Some(spring) => springs.push(spring),
                    None => left.push((ei, gives)),
                }
            }
            let plain = t.answers_kept();
            out.push(Sprung { tree, plain, springs, others: Vec::new() });
        }
        left.sort_unstable_by_key(|l| l.0);
        left
    }

    /// External row `ei` as a spring along `j` of `link`, which an impulse along it sets going by `gives`, unless the substep cannot
    /// follow it (`external/spring.rs`): beside such a one its joints' stops are met otherwise (`Part::block_terms`).
    fn spring(&self, (ei, tree, link, j): (usize, usize, usize, DVec3), gives: f64, h: f64) -> Option<Spring> {
        let (e, l) = (self.externals.get(ei)?, self.trees.get(tree)?.links.get(link)?);
        let ExternalKind::Compliant { stiffness, position, .. } = e.kind else { return None };
        if h * h * stiffness * gives > STIFF {
            return None;
        }
        let held = self.held_external(ei, &[Side::Dof { tree, link, j }, Side::Still, Side::Still], h);
        let start = position + e.moved;
        // As a row's: where the free motion has taken it, so that `c + h J v` is where the substep leaves it (`drift.rs`).
        let (travel, was, curve) = dof_travel(l, j, h);
        let lambda = if e.lambda_step > 0.0 { e.lambda * h / e.lambda_step } else { 0.0 };
        Some(Spring {
            entry: ei,
            kind: e.kind,
            link,
            j,
            at: 0,
            lambda,
            terms: STILL,
            moved: e.moved,
            place: At {
                c: start + travel - h * l.qd.dot(j),
                start,
                was,
                curve,
                spring: None,
                held: if h > 0.0 { held / h } else { 0.0 },
                gives,
                turns: false,
                saturated: false,
                mean: false,
                whole: false,
            },
            now: e.moved,
            held,
        })
    }
}

impl Part<'_> {
    /// Notes which joint rows stand on each sprung tree alone.
    pub(crate) fn note_others(&mut self, joint_rows: &[Row]) {
        for s in &mut self.sprung {
            let alone = |r: &Row| {
                let [a, b, c] = row_trees(r);
                [a, b, c].into_iter().flatten().all(|t| t == s.tree) && [a, b, c].iter().any(Option::is_some)
            };
            s.others.clear();
            s.others.extend(joint_rows.iter().enumerate().filter(|(_, r)| alone(r)).map(|(i, _)| i));
        }
    }

    /// Moves the springs' places on as [`crate::external::moved_external`] does a row's, before the positions are moved.
    pub(crate) fn move_springs(&mut self, h: f64) {
        for s in &mut self.sprung {
            if let Some(t) = self.trees.get(s.tree) {
                s.go_on(t, h);
            }
        }
    }

    /// Reads the springs' places as [`crate::external::measured_external`] does a row's, once the positions are projected.
    pub(crate) fn measure_springs(&mut self) {
        for s in &mut self.sprung {
            if let Some(t) = self.trees.get(s.tree) {
                s.read_places(t);
            }
        }
    }

    /// Adds the springs' impulses of the last substep to their joints' loads (`Part::record_impulses`).
    pub(crate) fn record_springs(&mut self) {
        for s in &self.sprung {
            let Some(t) = self.trees.get_mut(s.tree) else { continue };
            for spring in &s.springs {
                if let Some(l) = t.links.get_mut(spring.link) {
                    l.dyn_.joint_impulse += spring.j * (spring.lambda - spring.held);
                }
            }
        }
    }
}
