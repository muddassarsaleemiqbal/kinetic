//! Letting go of the part of a held loop force that would open the loop (#43, decisions §639).
//!
//! A loop joint's held force is what its rows carried in both of the last two substeps (`held.rs`), a guess that the loop
//! carries it through the next free motion too. On parts of a few grams that a heavy load jerks about, two substeps can
//! agree and the third not: the bars turn most of a radian in one, or the impacts on them alternate. The force then
//! pushes the two sides of the loop apart, or together, with nothing against it: 9.7 kN on a 10 g bar carried it off
//! the solver's numbers within one free motion.
//!
//! What a loop asks is that its two anchors keep together, so the force it holds can be no more than keeps their
//! accelerations from parting along it, given every other held force. Where the held forces as they stand would part a
//! loop's anchors along their force, or a joint and its stop, faster than [`PARTED`], every loop's and stop's force on
//! those trees is cut to what is needed of it, all together: the shares `0 ≤ s ≤ 1` of the forces kept with `s ⟂ (what each still lacks)`, a linear complementarity problem with bounds
//! (Cottle, Pang and Stone, *The Linear Complementarity Problem*, 1992), by projected Gauss-Seidel on the responses the
//! articulated-body passes give exactly. Loops and stops go together because an impact's impulses on them balance each
//! other on the links between: a stop's alone cut (§541) opened scene A's steering by 6 mm. So do a gear, an external row
//! that binds and a spring that turns its joint round within the substep (decisions §866): 27 MN held whole on a
//! cylinder's slide, the pins at its ends cut to half, turned a 1.1 t rod by 30 rad/s in one free motion. The rows give
//! back what is let go, as an impulse.
//!
//! Elsewhere nothing changes, to the bit: a machine's held forces, a truck's suspension carrying it or a sling its load,
//! part their loops far slower.

use std::collections::BTreeMap;

use kn_articulation::{Held, HeldRow, JointPlace, Tree};
use kn_body::Pose;
use kn_math::DVec3;

use crate::Scene;

/// The most the held forces may part a loop's anchors, or a joint and its stop, m/s² or rad/s², before they are cut: a
/// hundred g. What a loop carries of a push that comes in as a row, a tyre's on its wheel's carrier or a contact's, has
/// nothing against it in the free motion and parts the loop by that push over the parts' own mass, 40 to 120 m/s² on a car
/// riding a road; the rows put it back each substep. Cut for that, a car stepped at 60 Hz pitched a sixth less.
const PARTED: f64 = 1e3;
/// The most turns over the shares, and the change of a share they end at.
const TURNS: usize = 200;
const SETTLED: f64 = 1e-6;

/// Whose a held force is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Of {
    /// A joint's: its loop's or its stop's.
    Joint(usize),
    /// A gear's, or an external row's that binds.
    Row(HeldRow),
}

/// A loop's, a stop's or such a row's force among the held ones: on which trees, at which places in their `held`, and as it was kept.
pub(super) struct Force {
    pub(super) parts: Vec<(usize, usize, Held)>,
    /// Its size, N or N·m.
    size: f64,
}

impl Force {
    /// Holds the share `share` of it.
    pub(super) fn hold(&self, trees: &mut [Tree], share: f64) {
        for &(tree, at, whole) in &self.parts {
            if let Some(k) = trees.get_mut(tree).and_then(|t| t.held.get_mut(at)) {
                (k.force, k.moment, k.tau) = (whole.force * share, whole.moment * share, whole.tau * share);
            }
        }
    }

    /// How fast what it acts on accelerates along it, m/s² or rad/s²: a loop's anchors apart, a stop's joint off its stop.
    fn parting(&self, trees: &[Tree]) -> f64 {
        let along = |&(tree, _, whole): &(usize, usize, Held)| {
            let l = trees.get(tree)?.links.get(whole.link)?;
            let arm = l.pose.rotation * whole.local;
            let a = l.dyn_.a.lin + l.dyn_.a.ang.cross(arm) + l.v.ang.cross(l.v.point_velocity(arm));
            Some(whole.force.dot(a) + whole.tau.dot(l.dyn_.qdd))
        };
        self.parts.iter().filter_map(along).sum::<f64>() / self.size
    }
}

/// The accelerations along each of `forces` with those held as they stand on `trees`' trees `on`.
fn partings(trees: &mut [Tree], on: &[usize], forces: &[Force], (statics, g, h): (&[Pose], DVec3, f64)) -> Vec<f64> {
    for &tree in on {
        if let Some(t) = trees.get_mut(tree) {
            // A singular tree says nothing here: its free motion stops it, counted.
            t.articulated_body(statics, g, h);
        }
    }
    forces.iter().map(|f| f.parting(trees)).collect()
}

/// The share of each force needed: from the accelerations along them with none held, `free`, and those each adds whole,
/// `answers` (module documentation).
fn needed(free: &[f64], answers: &[Vec<f64>]) -> Vec<f64> {
    let mut shares = vec![1.0; free.len()];
    for _ in 0..TURNS {
        let mut change = 0.0_f64;
        for (i, &alone) in free.iter().enumerate() {
            let on = |c: &Vec<f64>| c.get(i).copied().unwrap_or(0.0);
            let own = answers.get(i).map_or(0.0, on);
            let all: f64 = answers.iter().zip(&shares).map(|(c, share)| on(c) * share).sum();
            let Some(share) = shares.get_mut(i) else { continue };
            let want = *share - (alone + all) / own;
            // What does not answer its own force says nothing: held whole.
            let want = if own > 0.0 && want.is_finite() { kn_math::det::clamp(want, 0.0, 1.0) } else { 1.0 };
            change = kn_math::det::max(change, (want - *share).abs());
            *share = want;
        }
        if change < SETTLED {
            break;
        }
    }
    shares
}

impl Scene<'_> {
    /// Cuts the forces held on the trees loop joints hold to what is needed of them, where they would part a loop's anchors
    /// or a joint and its stop over a free motion of `h` (module documentation).
    pub(super) fn cut_held(&mut self, h: f64) {
        if self.lone.roster.loops.is_empty() {
            return;
        }
        let looped = |j: usize| self.joints.get(j).is_some_and(|j| j.place == JointPlace::Loop);
        let on: Vec<usize> = (self.trees.iter().enumerate())
            .filter(|(_, t)| t.held.iter().any(|k| k.joint.is_some_and(looped)))
            .map(|(tree, _)| tree)
            .collect();
        if on.is_empty() {
            return;
        }
        let (owners, forces): (Vec<Of>, Vec<Force>) = self.forces_on(&on, false).into_iter().unzip();
        self.ready_passes(&on);
        let with = (self.statics, self.settings.gravity, h);
        let whole = partings(self.trees, &on, &forces, with);
        if whole.iter().all(|&a| a <= PARTED) {
            return;
        }
        for f in &forces {
            f.hold(self.trees, 0.0);
        }
        let free = partings(self.trees, &on, &forces, with);
        let mut answers = Vec::with_capacity(forces.len());
        for f in &forces {
            f.hold(self.trees, 1.0);
            let added = partings(self.trees, &on, &forces, with);
            f.hold(self.trees, 0.0);
            answers.push(added.iter().zip(&free).map(|(a, b)| a - b).collect::<Vec<f64>>());
        }
        for ((share, f), of) in needed(&free, &answers).into_iter().zip(&forces).zip(owners) {
            f.hold(self.trees, share);
            self.let_go(of, f, share);
        }
    }

    /// Takes down that only the share `share` of the force `f`, whose it is `of`, is held.
    pub(super) fn let_go(&mut self, of: Of, f: &Force, share: f64) {
        let joint = match of {
            Of::Joint(joint) => joint,
            Of::Row(row) => {
                let let_go = match row {
                    HeldRow::Coupling(c) => self.couplings.get_mut(c).map(|c| &mut c.let_go),
                    HeldRow::External(e) | HeldRow::Spring(e) => self.externals.get_mut(e).map(|e| &mut e.let_go),
                };
                if let Some(let_go) = let_go {
                    *let_go = 1.0 - (1.0 - *let_go) * share;
                }
                return;
            }
        };
        let Some(j) = self.joints.get_mut(joint) else { return };
        if j.place == JointPlace::Loop {
            j.let_go = 1.0 - (1.0 - j.let_go) * share;
        } else {
            j.held = j.held.map(|x| x * share);
        }
        // Found here, the stop is a constant force like the rest: its joint does not lean on it (`lean.rs`).
        for &(tree, at, _) in &f.parts {
            if let Some(k) = self.trees.get_mut(tree).and_then(|t| t.held.get_mut(at)) {
                k.stop = false;
            }
        }
    }

    /// The loops', stops' and binding rows' forces held on the trees `on`, by whose they are, and with `springs` those of the
    /// springs that the substep can follow too.
    pub(super) fn forces_on(&self, on: &[usize], springs: bool) -> BTreeMap<Of, Force> {
        let mut forces: BTreeMap<Of, Force> = BTreeMap::new();
        for &tree in on {
            let held = self.trees.get(tree).map_or(&[][..], |t| &t.held);
            for (at, k) in held.iter().enumerate() {
                let Some(of) = k.joint.map(Of::Joint).or(k.row.map(Of::Row)) else { continue };
                if !springs && matches!(of, Of::Row(HeldRow::Spring(_))) {
                    continue;
                }
                let size = k.force.length() + k.tau.length();
                let f = forces.entry(of).or_insert(Force { parts: Vec::new(), size });
                f.size = kn_math::det::max(f.size, size);
                f.parts.push((tree, at, *k));
            }
        }
        forces
    }

    /// Readies the trees `on` for articulated-body passes at the substep's start: their drives, and the rates their dampers
    /// read, as the free motion will set them.
    fn ready_passes(&mut self, on: &[usize]) {
        let drives = self.drives();
        for &tree in on {
            let Some(t) = self.trees.get_mut(tree) else { continue };
            for (link, l) in t.links.iter_mut().enumerate() {
                (l.dyn_.drive, l.dyn_.drive_damping) = drives.get(&(tree, link)).copied().unwrap_or((0.0, 0.0));
                (l.rk.qd0, l.rk.v_damp) = (l.qd, None);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::needed;

    /// One force that parts its loop at 30 m/s² where 10 of it only undoes what the rest does: a quarter is needed. One the
    /// loop runs from asks for all it has, and one that pushes the way the loop already goes for none.
    #[test]
    fn a_force_is_cut_to_what_its_loop_needs_of_it() {
        for (free, own, share) in [(-10.0, 40.0, 0.25), (-50.0, 40.0, 1.0), (5.0, 40.0, 0.0)] {
            let got = needed(&[free], &[vec![own]])[0];
            assert!((got - share).abs() < 1e-12, "{got} against {share}");
        }
    }

    /// Two forces that push the same part, each answering the other's by half: by hand, `4 a + 2 b = 3` and
    /// `2 a + 4 b = 3` give a half of each.
    #[test]
    fn forces_on_one_part_share_it() {
        let got = needed(&[-3.0, -3.0], &[vec![4.0, 2.0], vec![2.0, 4.0]]);
        assert!(got.iter().all(|s| (s - 0.5).abs() < 1e-5), "{got:?}");
    }
}
