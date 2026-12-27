//! Springs and dampers on a tree's own joints, solved within the tree (decisions §1370). A person is held up by thirty
//! compliant rows, each on one joint's coordinates (`external.rs`), and as rows of a joint block they cost it a 35-row
//! matrix, its factorisation and its active set, solved in turns with the contacts of the boots that those same muscles
//! press down. But such a row's impulse is known once the joint's rate is, `λ = −S (b + j · q̇)`, `S = 1 / γ` with its own
//! terms ([`Terms`]) for the pass, unless it stands at a bound, and then it is known at once. So the rows inside their bounds
//! go into their joints' inertia for the pass ([`Tree::answer_sprung`]), those at a bound push with it, and the contacts and
//! what is left of the blocks (a stop, a stance) are solved on a tree that answers with its muscles in it. After it, any row
//! found past a bound is put at it, and any whose rate now asks for less is let go of it, and the pass is taken again from
//! where it stands. The equations are the block's own: only who solves them changes.
//!
//! [`Tree::answer_sprung`]: kn_articulation::Tree::answer_sprung

use kn_articulation::ExternalKind;
use kn_math::DMat3;

use crate::block::Block;
use crate::part::Part;
use crate::rows::{Kind, Row, row_trees};
use crate::solve::near::MOST;
use crate::springs::Sprung;

/// How many turns a pass takes with each contact's friction bound to its normal, before its friction is held to what it was as the
/// pass began.
///
/// With friction bound to the normal a pass may have no answer the turns come to. A straight arm that slides toward its shoulder is
/// one: the friction under its palm turns the arm into the ground, the ground pushes harder for it, and the friction grows with that
/// (Painlevé 1895; Stewart, "Rigid-body dynamics with friction and impact", *SIAM Review* 42, 2000). With its muscles inside
/// their bounds it jammed, 47 N·s under the palm, which asked fourteen times what the wrist can give; with them at their bounds it slid
/// free, and they asked for less; turn about. Friction that stands between bounds which are known (Tresca's) makes the
/// contacts, the stops and the springs one convex problem, which has one answer, and its friction can only hold back
/// (Haslinger, Hlaváček and Nečas, "Numerical methods for unilateral problems in solid mechanics", *Handbook of Numerical Analysis* 4, 1996). Its
/// bounds are those of the pass before, or of the last substep, so the friction is one pass late (decisions §1597).
const COULOMB: usize = 6;
/// How many turns a pass lets go of rows that ask for less than the bound they stand at. From then on one at its bound stays there, so
/// that each turn puts one more at its bound, or meets one more stop, and the turns end.
const LETS_GO: usize = 12;
/// How far past its bound a row's impulse may stand, of the bound's own size.
const PAST: f64 = 1e-9;
/// The speed at which a stop left out of the solve is met, in m/s or rad/s.
const MET: f64 = 1e-9;

/// Whether a row asks for an impulse that is a line in its velocity between two bounds, and nothing else hangs on it: a stop, or a
/// spring the substep can follow.
fn is_line(row: &Row, h: f64) -> bool {
    match row.kind {
        Kind::Limit => true,
        Kind::External { kind: ExternalKind::Compliant { .. }, mean: false, partner: None, coulomb: None, .. } => {
            !crate::external::is_stiff(&row.kind, h)
        }
        _ => false,
    }
}

/// The blocks that stand on none of the `sprung` trees, and the rows of the others, those that share a tree together. The springs
/// joined all of a tree's rows in one block; without them its stops fall into several, and each would be solved against the
/// others' last answer.
fn by_tree<'b>(rows: &[Row], blocks: &'b [Block], sprung: &[Sprung]) -> (Vec<&'b Block>, Vec<Vec<usize>>) {
    let mut apart = Vec::new();
    let kept = |s: &Sprung| (vec![s.tree], s.others.clone());
    let mut joined: Vec<(Vec<usize>, Vec<usize>)> = sprung.iter().map(kept).collect();
    for block in blocks {
        let of = |r: &usize| rows.get(*r).map(row_trees).into_iter().flatten().flatten();
        let mut trees: Vec<usize> = block.rows.iter().flat_map(of).collect();
        if !trees.iter().any(|t| sprung.iter().any(|s| s.tree == *t)) {
            apart.push(block);
            continue;
        }
        let mut members = block.rows.clone();
        joined.retain_mut(|(on, theirs)| {
            let meets = on.iter().any(|t| trees.contains(t));
            if meets {
                trees.append(on);
                members.append(theirs);
            }
            !meets
        });
        members.sort_unstable();
        joined.push((trees, members));
    }
    (apart, joined.into_iter().map(|(_, members)| members).collect())
}

impl Part<'_> {
    /// The blocks of the joint rows kept out of the substep's blocks ([`Sprung::keeps`]) whose stops are to be brought back to
    /// where they stand (`project.rs`), a tree's together.
    pub(crate) fn met_stops(&mut self, rows: &[Row], h: f64) -> Vec<Block> {
        let kept: Vec<Vec<usize>> = self.sprung.iter().map(|s| s.others.clone()).collect();
        let met = |part: &mut Self, r: usize| {
            rows.get(r).is_some_and(|row| row.kind == Kind::Limit && part.row_target(row, h).is_some())
        };
        kept.into_iter()
            .filter_map(|others| {
                let any = others.iter().any(|&r| met(self, r));
                any.then(|| self.immutable_matrix(rows, others))
            })
            .collect()
    }

    /// A pass on a part with sprung trees: [`Part::sweep`] on what they answer, their rows' impulses found from it, and again
    /// while a row's bound says otherwise.
    pub(super) fn sweep_sprung(&mut self, rows: &mut [Row], blocks: &[Block], bias: bool) {
        let h = self.h;
        // The contacts' own masses, which their springs and dampers are sized by, are those with the muscles still.
        for i in crate::solve::first_contact(rows)..rows.len() {
            self.mass_of(rows, i);
        }
        let mut sprung = core::mem::take(&mut self.sprung);
        // They start the biased pass at the bounds their last impulses stood at, and the relaxing one at the biased one's.
        for spring in sprung.iter_mut().flat_map(|s| &mut s.springs) {
            spring.begin(h, !bias);
            if !bias {
                continue;
            }
            let ((least, most), lambda) = (spring.bounds(), spring.lambda);
            let slack = 1e-9 * h * (most - least);
            // A slack one, its two bounds one, stands at it whatever its rate.
            spring.at =
                if least >= most || lambda >= h * most - slack { 1 } else { -i8::from(lambda <= h * least + slack) };
        }
        let (apart, mut joined) = by_tree(rows, blocks, &sprung);
        // A stop that pushes nothing is left out until it is met.
        let still = |r: &usize| rows.get(*r).is_some_and(|row| row.kind == Kind::Limit && row.lambda == 0.0);
        let mut idle: Vec<usize> = joined.iter().flatten().filter(|r| still(r)).copied().collect();
        // Contacts that are swept through the trees, not on a matrix of their own, read the links' own answers.
        let through = !(0..=MOST).contains(&(rows.len() - crate::solve::first_contact(rows)));
        // What each contact row pushes as the pass begins.
        let pushed: Vec<f64> = rows.iter().skip(crate::solve::first_contact(rows)).map(|r| r.lambda.abs()).collect();
        for turn in 0.. {
            if turn == COULOMB {
                self.rubs.clone_from(&pushed);
            }
            for s in &mut sprung {
                self.answer_with(s, through);
            }
            self.sprung = sprung;
            // The blocks' own matrices are those of the trees as they were: found again where they answer otherwise now.
            let mut blocks: Vec<Block> = apart.iter().map(|&b| b.clone()).collect();
            if turn == 0 {
                self.push_known(rows, &mut joined, !bias);
            }
            let bears = |members: &Vec<usize>| -> Vec<usize> {
                members.iter().filter(|r| !idle.contains(r)).copied().collect()
            };
            // Stops and grips are solved with the contacts, where those are solved on their matrix; others are a block, solved in
            // turns with them.
            let mut held: Vec<usize> = Vec::new();
            for mut members in joined.iter().map(bears).filter(|m| !m.is_empty()) {
                if !through && members.iter().all(|&r| rows.get(r).is_some_and(|row| is_line(row, h))) {
                    held.append(&mut members);
                } else {
                    blocks.push(self.immutable_matrix(rows, members));
                }
            }
            self.sweep_rows(rows, &mut blocks, &held, bias);
            sprung = core::mem::take(&mut self.sprung);
            let mut stands = true;
            for s in &mut sprung {
                stands &= self.read_springs(s, turn + 1 < LETS_GO);
            }
            stands &= self.none_met(rows, &mut idle, !bias);
            if stands {
                break;
            }
        }
        self.rubs.clear();
        // The projection moves the trees by what they answer without their springs; after the relaxing pass nothing asks before their
        // inertias are found again (`keep_momenta`).
        for s in sprung.iter().filter(|_| bias) {
            if let Some(t) = self.trees.get_mut(s.tree) {
                t.answer_as(&s.plain, through);
            }
        }
        self.sprung = sprung;
        self.flush_trees();
    }

    /// Gives the trees the impulses of the joint rows whose two bounds are one, a stance's push or a slack drive, which no answer
    /// changes, and takes those rows out of `joined`.
    fn push_known(&mut self, rows: &mut [Row], joined: &mut [Vec<usize>], relaxing: bool) {
        let h = self.h;
        for members in joined {
            members.retain(|&r| {
                let Some(row) = rows.get(r).filter(|row| matches!(row.kind, Kind::External { .. })) else {
                    return true;
                };
                let t = self.terms(row, h, relaxing);
                if t.lo < t.hi {
                    return true;
                }
                self.push_rows([(row, t.hi - row.lambda)].into_iter());
                if let Some(row) = rows.get_mut(r) {
                    row.lambda = t.hi;
                }
                false
            });
        }
    }

    /// Whether none of the stops left out as `idle` is met as things stand; those that are, are idle no more.
    fn none_met(&mut self, rows: &[Row], idle: &mut Vec<usize>, relaxing: bool) -> bool {
        let (h, all) = (self.h, idle.len());
        idle.retain(|&r| rows.get(r).is_none_or(|row| self.terms(row, h, relaxing).r >= -MET));
        idle.len() == all
    }

    /// Puts tree `s.tree`'s springs that are inside their bounds into its joints, and gives it what each spring's impulse
    /// lacks as things stand: with the tree at rest otherwise, it then moves to where every one of them is met.
    fn answer_with(&mut self, s: &mut Sprung, through: bool) {
        let Some(tree) = self.trees.get_mut(s.tree) else { return };
        tree.flush();
        let mut on = vec![DMat3::ZERO; tree.links.len()];
        let mut pushes = Vec::with_capacity(s.springs.len());
        for spring in &mut s.springs {
            let (t, was) = (spring.terms, spring.lambda);
            let to = match spring.at {
                0 if t.soft > 0.0 => {
                    let stiff = 1.0 / t.soft;
                    if let Some(k) = on.get_mut(spring.link) {
                        let j = spring.j;
                        *k += DMat3::from_cols(j * (j.x * stiff), j * (j.y * stiff), j * (j.z * stiff));
                    }
                    -stiff * (t.r + spring.rate(tree))
                }
                at => {
                    let to = if at >= 0 { t.hi } else { t.lo };
                    spring.lambda = to;
                    to
                }
            };
            pushes.push(spring.push(to - was));
        }
        tree.answer_sprung(&on);
        if through {
            tree.compute_omega();
        }
        tree.push_impulse(&pushes);
    }

    /// Reads the springs' impulses from the rates the pass left, and whether each stands where it was taken to; one that does
    /// not is put at its bound, or, while the pass `lets_go`, let go of it, for the next turn.
    fn read_springs(&mut self, s: &mut Sprung, lets_go: bool) -> bool {
        let Some(tree) = self.trees.get_mut(s.tree) else { return true };
        tree.flush();
        let mut stands = true;
        for spring in &mut s.springs {
            let t = spring.terms;
            let r = t.r + spring.rate(tree);
            if spring.at == 0 && t.soft > 0.0 {
                let lambda = -r / t.soft;
                let slack = PAST * kn_math::det::max(t.lo.abs(), t.hi.abs());
                if lambda > t.hi + slack || lambda < t.lo - slack {
                    spring.at = if lambda > t.hi { 1 } else { -1 };
                    stands = false;
                }
                spring.lambda = lambda;
            } else if lets_go && t.soft > 0.0 {
                // At its most it stays while its rate still asks for more.
                let asks = -(r + t.soft * spring.lambda);
                if (spring.at > 0 && asks < 0.0 || spring.at < 0 && asks > 0.0) && t.lo < t.hi {
                    spring.at = 0;
                    stands = false;
                }
            }
        }
        stands
    }
}
