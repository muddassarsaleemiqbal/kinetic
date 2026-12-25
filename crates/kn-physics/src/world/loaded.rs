//! Finer substeps and stiffer contacts for a body pressed far above its own weight (#67, decisions §125).
//!
//! A soft contact's stiffness is its row's effective mass times a fixed natural frequency squared (Catto,
//! "Solver2D", 2024), so a body held against the ground by a force `R` times its weight sags `R` times as deep as it
//! does under its weight alone: a 12 kg member pressed by 5 kN sank 1.8 mm. Raising the frequency alone lets the
//! substep's `h ω` grow past what the soft step holds steady (decisions §101: every contact at 240 Hz in a 1/240 s
//! substep failed seven tests). Here a step is split `k` ways for such a body and its contacts' frequency raised
//! `k` times with it: `h ω` a substep is what it always is, as stable, and the sag falls `k²` times.

use core::sync::atomic::{AtomicUsize, Ordering};

use rayon::prelude::*;

use super::World;
use kn_body::Place;

/// Contact pairs, or trees, a thread takes at a time.
const PAIR_CHUNK: usize = 256;

/// Standard gravity, m/s²: a load is counted in weights of the body it presses, whatever the world's gravity.
const G0: f64 = 9.806_65;
/// A body may carry this many of its own weights at its contacts before its step is split: a stack of two equal
/// bodies carries two at the bottom one, and a little more while something light rests on it.
const LOAD_OK: f64 = 2.5;
/// How long a contact's load is to be held before it splits the step, s: one and a half periods of a contact at
/// its base frequency (`Settings::contact_hertz`, 30 Hz). A strike's force lasts about half a period; made
/// stiffer while it pressed a body deep, a contact threw it out with the energy its new spring held there (a woken
/// pile held three times the energy of the block that struck it).
const HOLD: f64 = 0.05;

/// A body's load as its contacts have held it (`World::pressed`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Pressed {
    /// Steps its contacts have held a load that splits the step, in a row.
    steps: u32,
    /// The split its contacts' load has earned: the least they held over the window, raised one at most each
    /// window (each raise stiffens a contact that may already be pressed deep).
    split: u32,
}

impl World {
    /// Each tree's split for its contacts' loads (1 where none needs one), at most `most`.
    ///
    /// Only a lone free body (a single body or a composite on no joint) is split: a link's contact rows carry its
    /// tree's articulated mass, which its own mass does not tell. Its load is the largest force any of its contact
    /// pairs held last step, in its own weights, `R`, and its split `k` the least whole number with
    /// `R / k² ≤ LOAD_OK`, so its contacts sag no more than under `LOAD_OK` of its weights unsplit. A contact's load
    /// counts once held for [`HOLD`] (a strike is not a load), and then raises the split one at a time; a force
    /// applied to the body this step counts at once (it presses no deeper before the split than after). Read from
    /// the kept impulses, before they are rescaled to this step's substep.
    pub(super) fn load_splits(&mut self, most: usize) -> Vec<usize> {
        let h = self.impulse_step;
        // Each pair's force on the thread pool, each tree keeping the most any of its pairs asks for (a maximum, the same in
        // any order).
        let held: Vec<AtomicUsize> = (0..self.trees.len()).map(|_| AtomicUsize::new(0)).collect();
        self.contacts.pairs().par_iter().with_min_len(PAIR_CHUNK).for_each(|pair| {
            let force = self.contacts.points_of(pair).iter().map(|p| p.lambda_n.max(0.0)).sum::<f64>();
            let force = if h > 0.0 { force / h } else { 0.0 };
            for body in [pair.a, pair.b] {
                let Some((tree, mass)) = self.lone_mass(body) else { continue };
                if let Some(s) = held.get(tree) {
                    s.fetch_max(split_for(force / (mass * G0), most), Ordering::Relaxed);
                }
            }
        });
        let mut window = 1_u32;
        while f64::from(window) * self.settings.step.value() < HOLD {
            window += 1;
        }
        // Then each tree with a load, side by side: the split its load has earned, and what its body keeps of it.
        let (trees, pressed) = (&self.trees, &self.pressed);
        let earned: Vec<Option<(usize, Pressed, usize)>> = held
            .into_par_iter()
            .enumerate()
            .with_min_len(PAIR_CHUNK)
            .map(|(tree, k)| {
                let k = k.into_inner();
                let root = trees.get(tree).filter(|t| !t.asleep)?.links.first()?;
                let p = pressed.get(root.body).copied().unwrap_or_default();
                if k == 0 {
                    // Off the ground, nothing holds a load: what it comes down with next is a strike's.
                    return (p.steps > 0).then_some((root.body, Pressed::default(), 1));
                }
                let p = p.after(u32::try_from(k).unwrap_or(u32::MAX), window);
                // What is put on a composite's bodies is kept on them (`kn-articulation`, `Rider`).
                let force = root.riders.iter().fold(root.force, |sum, r| sum + r.force);
                let applied = split_for(force.length() / (root.mass * G0), most);
                Some((root.body, p, usize::try_from(p.split).unwrap_or(1).max(applied).clamp(1, most)))
            })
            .collect();
        let mut splits = vec![1; self.trees.len()];
        for ((body, p, split), s) in earned.into_iter().zip(splits.iter_mut()).filter_map(|(e, s)| Some((e?, s))) {
            if self.pressed.len() <= body {
                self.pressed.resize(body + 1, Pressed::default());
            }
            if let Some(kept) = self.pressed.get_mut(body) {
                *kept = p;
            }
            *s = split;
        }
        splits
    }

    /// A lone free body's tree and mass, if `body` is one and awake.
    fn lone_mass(&self, body: usize) -> Option<(usize, f64)> {
        let Place::Link { tree, .. } = self.bodies.get(body)?.place else { return None };
        let t = self.trees.get(tree).filter(|t| !t.asleep)?;
        let [link] = t.links.as_slice() else { return None };
        (link.parent == kn_articulation::Parent::Free && link.mass > 0.0).then_some((tree, link.mass))
    }
}

impl Pressed {
    /// The body's load after a step whose contacts held a load that splits it `k` ways, over a window of `window`
    /// steps.
    fn after(self, k: u32, window: u32) -> Self {
        if k <= 1 {
            return Self::default();
        }
        let steps = self.steps.saturating_add(1);
        let split = if steps < window {
            1
        } else if self.split <= 1 {
            k.min(2)
        } else if k < self.split {
            k
        } else if steps.is_multiple_of(window) {
            (self.split + 1).min(k)
        } else {
            self.split
        };
        Self { steps, split }
    }
}

/// The least `k`, from 1 to `most`, with `ratio / k² ≤ LOAD_OK`.
fn split_for(ratio: f64, most: usize) -> usize {
    let mut k = 1;
    while k < most && ratio > LOAD_OK * f64::from(u32::try_from(k * k).unwrap_or(u32::MAX)) {
        k += 1;
    }
    k
}
