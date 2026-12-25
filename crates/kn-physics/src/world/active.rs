//! Contacts found again for the awake bodies alone, while nothing else can change (`docs/decisions.md` §37; ported
//! from the detection spike, `kinetic-research/spikes/detect`).
//!
//! A pile asleep but for a few bodies paid a full search every step: every body read, every enlarged box's pair
//! filtered, every manifold collided again (scene G at rest: 0.39 ms a step of search for 20 awake links). Between
//! edits, moves by hand and changes of sleep, a body asleep or static keeps its pose, its bounds and its pairs, and a
//! pair of two such bodies collided again keeps its manifold bit for bit, if it would keep it at all (`kn-contact`,
//! `narrow_active`). So after a full search the world keeps a schedule: the awake bodies, the filtered enlarged-box
//! pairs with an awake side, and the places of the contact runs with an awake side. While the edits, the moves and
//! every tree's sleep are as they were, a step's search refreshes the awake bodies' bounds, tests those pairs, collides
//! them and patches their runs in pair order; the set comes out as a full search's would. Anything else, or a schedule
//! too large to pay (more than [`MOST`] awake bodies, or more than [`DENSE`] in a set of over [`DENSE_PAIRS`] pairs,
//! where the spike's sparse path no longer gained), takes the full search.

use kn_body::profile::phase;

use super::World;

/// The most awake bodies a schedule is kept for (the spike's measured crossover).
const MOST: usize = 1024;
/// The most awake bodies a schedule is kept for in a set of more than [`DENSE_PAIRS`] pairs.
const DENSE: usize = 900;
const DENSE_PAIRS: usize = 1000;

/// Cached `welded_to(body)` per body and the structure epoch it was computed at.
pub(crate) type WeldedCache = (u64, Vec<Option<(usize, usize)>>);

/// The search's schedule (module documentation).
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Active {
    /// Whether the schedule holds for the set as it stands.
    valid: bool,
    /// The edits and moves by hand when it was made.
    epoch: (u64, u64),
    /// Each tree's sleep when it was made.
    mask: Vec<bool>,
    /// The awake bodies, sorted.
    bodies: Vec<usize>,
    /// The enlarged-box pairs with an awake side that pass the filters, sorted.
    edges: Vec<(usize, usize)>,
    /// The places in the contact set of the runs with an awake side, sorted.
    runs: Vec<usize>,
    /// The link groups (`sleep.rs`) and the edits they were found at.
    pub(crate) groups: Option<(u64, Vec<usize>)>,
    /// Cached `welded_to(body)` per body and the structure epoch it was computed at (`detect.rs`).
    pub(crate) welded: Option<WeldedCache>,
    /// Every search full, for the detection gate's reference world (`World::set_full_detection`).
    pub(crate) full: bool,
    /// Edits that changed only a body's mass (`World::set_mass`): they move no bounds and no manifold, so the
    /// schedule and the link groups outlive them (a bucket poured every step).
    pub(crate) mass_edits: u64,
    /// Edits that only added an external row to one tree, or took one from it (a standing foot's row on its ground): they
    /// change neither what touches what nor which trees move together ([`World::touching`]).
    pub(crate) row_edits: u64,
    /// Every edit of the external rows alone, and of no body, joint or coupling.
    #[serde(default)]
    pub(crate) tie_edits: u64,
    /// Searches made on the schedule, and kept turns of a search over several steps, since the world was made.
    pub(crate) scheduled: u64,
}

impl World {
    /// Makes every contact search a full one, as before the schedule: the reference a gate compares the scheduled
    /// search with, step by step (`kn-stress`, `gate.rs`).
    pub fn set_full_detection(&mut self, full: bool) {
        self.active.full = full;
        self.active.valid = false;
    }

    /// Contact searches made on the schedule or as kept turns rather than in full, since the world was made.
    #[must_use]
    pub fn scheduled_searches(&self) -> u64 {
        self.active.scheduled
    }

    /// A fingerprint of everything detection and sleep leave for the step (FNV-1a over the bits): every contact pair,
    /// its manifold's pose and reach and every field of every point, and each tree's sleep, still time, window and
    /// flags. Two worlds stepped alike, one with full searches, must agree on it at every step.
    #[must_use]
    pub fn detection_print(&self) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        let mut eat = |x: u64| {
            for byte in x.to_le_bytes() {
                h = (h ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
            }
        };
        let index = |x: usize| u64::try_from(x).unwrap_or(u64::MAX);
        for p in self.contacts.pairs() {
            eat(index(p.a));
            eat(index(p.b));
            let pose = p.found.relative;
            for x in pose.rotation.to_array().into_iter().chain(pose.position.to_array()).chain([p.found.reach]) {
                eat(x.to_bits());
            }
            for q in self.contacts.points_of(p) {
                let vectors =
                    [q.local_a, q.local_b, q.normal, q.local_n, q.centre_a, q.centre_b, q.stick[0], q.stick[1]];
                for x in vectors.iter().flat_map(|v| v.to_array()) {
                    eat(x.to_bits());
                }
                for x in [q.friction, q.lambda_n, q.blow, q.lambda_t[0], q.lambda_t[1], q.round[0], q.round[1]] {
                    eat(x.to_bits());
                }
                eat(u64::from(q.features.0) << 32 | u64::from(q.features.1));
                q.mean.get().unwrap_or_default().iter().for_each(|x| eat(x.to_bits()));
                eat(u64::from(q.anchored) | u64::from(q.mean.get().is_some()) << 1);
            }
        }
        for t in &self.trees {
            eat(u64::from(t.asleep) | u64::from(t.touched) << 1 | u64::from(t.poked) << 2);
            eat(t.still_time.to_bits());
            eat(t.rest_age.to_bits());
        }
        h
    }

    /// The edits that change what touches what: every edit but those of a body's mass alone.
    pub(crate) fn structure(&self) -> u64 {
        self.edits.saturating_sub(self.active.mass_edits)
    }

    /// The edits that can change which bodies touch and which trees move together: [`World::structure`]'s but those of rows
    /// on one tree alone. People who walk from one plate to the next set a foot on new ground at nearly every step of
    /// the world, and each time the whole contact search and the link groups were made again (decisions §1381).
    pub(crate) fn touching(&self) -> u64 {
        self.structure().saturating_sub(self.active.row_edits)
    }

    /// Notes that external row `ri` was added, or is about to be taken away: an edit of [`World::touching`] too if it joins
    /// two trees.
    pub(super) fn note_row(&mut self, ri: usize) {
        self.edit_rows();
        if self.trees_under(ri).into_iter().flatten().count() < 2 {
            self.active.row_edits += 1;
        }
    }

    /// The trees a loop over them all takes a task through, at least, for a task to go through some `links` links: a hundred
    /// people are a hundred trees of fifteen, and as many crates are a hundred of one.
    pub(super) fn trees_a_task(&self, links: usize) -> usize {
        let each = self.awake_links / self.trees.len().max(1);
        (links / each.max(1)).max(1)
    }

    /// Has the next contact search look at everything: the contacts were changed behind the schedule's back.
    pub(super) const fn forget_schedule(&mut self) {
        self.active.valid = false;
    }

    /// The step's contact search with a one-step span (module documentation).
    pub(super) fn detect_active(&mut self) {
        let dt = self.span();
        let epoch = (self.touching(), self.moves);
        let stable = !self.active.full
            && self.active.valid
            && self.active.epoch == epoch
            && self.active.mask.iter().copied().eq(self.trees.iter().map(|t| t.asleep));
        if !stable {
            let pairs = phase("broad", || self.broad_phase());
            phase("narrow", || self.narrow_phase(&pairs));
            self.active.valid = false;
            // Not made on every step of a scene edited every step (a collapse breaking welds).
            if !self.active.full && self.active.epoch == epoch {
                phase("broad.schedule", || self.schedule(dt));
            }
            self.active.epoch = epoch;
            return;
        }
        self.active.scheduled += 1;
        let pairs: Vec<(usize, usize)> = phase("broad", || {
            let (mut broad, mut now) = (core::mem::take(&mut self.broad), core::mem::take(&mut self.now));
            let world: &Self = self;
            let pushed = world.pushed_trees();
            let changed = broad.refresh_active(
                &mut now,
                (&world.bodies, &world.groups),
                &world.active.bodies,
                kn_units::Seconds::new(dt),
                |b| world.now_of(b, &pushed),
            );
            (self.broad, self.now) = (broad, now);
            if changed {
                self.active.edges = self.active_edges();
            }
            self.active.edges.iter().copied().filter(|&(a, b)| self.broad.tight_overlap(a, b)).collect()
        });
        phase("narrow", || {
            let ctx = (self.now.as_slice(), self.bodies.as_slice(), dt);
            kn_contact::narrow_active(&mut self.contacts, &mut self.spare_contacts, &mut self.active.runs, &pairs, ctx);
            if self.fold_contacts() {
                self.active.runs = self.awake_runs();
            }
        });
    }

    /// Makes the schedule from the set a full search just found, if it will pay and every pair with no awake side
    /// would keep its manifold.
    fn schedule(&mut self, dt: f64) {
        let bodies: Vec<usize> = self.now.iter().enumerate().filter_map(|(i, n)| n.awake.then_some(i)).collect();
        let pairs = self.contacts.pairs().len();
        if bodies.len() > MOST
            || (bodies.len() > DENSE && pairs > DENSE_PAIRS)
            || !kn_contact::sleepers_keep(&self.contacts, &self.now, &self.bodies, kn_units::Seconds::new(dt))
        {
            return;
        }
        self.active.mask = self.trees.iter().map(|t| t.asleep).collect();
        self.active.bodies = bodies;
        self.active.edges = self.active_edges();
        self.active.runs = self.awake_runs();
        self.active.valid = true;
    }

    /// The contact set's pairs with an awake side, by their places in it.
    fn awake_runs(&self) -> Vec<usize> {
        let awake = |b: usize| self.now.get(b).is_some_and(|n| n.awake);
        self.contacts.pairs().iter().enumerate().filter_map(|(i, p)| (awake(p.a) || awake(p.b)).then_some(i)).collect()
    }

    /// The enlarged-box pairs with an awake side that pass the broad phase's filters (`Broad::pairs` and the welds'
    /// in [`World::broad_phase`]), before the tight test.
    fn active_edges(&self) -> Vec<(usize, usize)> {
        let awake = |b: usize| self.now.get(b).is_some_and(|n| n.awake);
        let group = |x: usize| self.groups.get(x).copied().unwrap_or(0);
        self.broad
            .fat_pairs()
            .iter()
            .copied()
            .filter(|&(a, b)| {
                (awake(a) || awake(b))
                    && (group(a) == 0 || group(a) != group(b))
                    && !self.joined_shut((a, b))
                    && self.ignored.binary_search(&(a, b)).is_err()
                    && self.layers_allow(a, b)
                    && self.parting.binary_search(&(a, b)).is_err()
                    && self.may_touch(self.welded_to(a), self.welded_to(b))
            })
            .collect()
    }
}
