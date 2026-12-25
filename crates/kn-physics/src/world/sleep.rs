//! Sleep, decided tree by tree next to what moves, and waking (`docs/decisions.md` §37).
//!
//! An island slept only when every tree in it was still (Catto, Box2D's island sleeping), so in scene G's pile of
//! 1,800 bodies one tree rocking or settling kept all of them awake, and a few trees settling in turn kept restarting
//! the whole island's clock. Here:
//!
//! - A tree that moves (its speed and its sleep window, `kn-articulation` `rest.rs`) or that something outside the
//!   solver acted on since the last update (`Tree::poked`: a force, a mass, a joint, a rope, a split) is *blocking*,
//!   and so is every tree tied to one by a coupling, a rope or a loop joint (its link group).
//! - An awake tree in a contact pair with a blocking one is *held*: it stays awake, its still time reset (a buffer of
//!   one contact between what moves and what sleeps).
//! - Every other awake tree counts its own still time, and falls asleep once that reaches [`SLEEP_TIME`] with its
//!   whole link group ready, and beside an awake neighbour only if it is at least as heavy (below). A drive does not
//!   keep a tree awake by itself: a tree still under a steady drive is at rest, and only a changed drive (or a row
//!   set to a new kind) acts on it again and wakes it (`tyres-tracks-rail.md` §4.2, step 6). A driven tree is still
//!   only where its points stayed within the sleep range over its window (`kn_articulation::in_strict_range`), not by
//!   its speed alone: a drive can move a tree slower than the sleep speed for longer than the sleep time.
//!
//! Waking mirrors it. A sleeping tree in a pair with an awake blocking tree is woken *quietly* (it alone: it is held
//! at the next update, so the wake spreads only as far as the motion does). A touch faster than [`WAKE_SPEED`] wakes
//! the touched tree and the sleepers it pushes on. A tree disturbed from sleep from outside (a force, an edit) or
//! added wakes its whole island. A sleeping tree is a wall to an awake neighbour.

use rayon::prelude::*;

use super::World;
use kn_articulation::{sleep, speed};
use kn_body::profile::phase;
use kn_constraint::through;

/// A tree still for this long (s) falls asleep.
pub(super) const SLEEP_TIME: f64 = 0.5;
/// An awake body touching a sleeping one faster than this at their contact (m/s) wakes it.
const WAKE_SPEED: f64 = 0.1;
/// Links a task goes through at least, where a pass reads or moves on every link of a tree.
const LINKS_A_TASK: usize = 256;
/// Trees and pairs a task takes at least: a pass over every tree reads or sets a few flags, and a task of fewer trees
/// cost more to hand over than to run (spike `achain`).
const TREES_A_TASK: usize = 256;
const PAIRS_A_TASK: usize = 256;

/// What the sleep update reads of a tree before anything of it changes.
struct Seen {
    /// Whether it moves, `None` for a tree that sleeps or has no links.
    fast: Option<bool>,
    /// Whether it has a still time to put back, or nothing in it to keep it awake.
    stale: bool,
    /// Whether it reads still and yet has gone past the sleep range since its window started: moving, if it is driven.
    strays: bool,
}

impl World {
    /// Whether each tree sleeps, in their order.
    pub(super) fn sleepers(&self) -> Vec<bool> {
        self.trees.par_iter().with_min_len(TREES_A_TASK).map(|t| t.asleep).collect()
    }

    /// Whether those trees sleep that slept in `then`, and no others.
    pub(super) fn sleep_as(&self, then: &[bool]) -> bool {
        let both = self.trees.par_iter().with_min_len(TREES_A_TASK).zip(then);
        self.trees.len() == then.len() && both.all(|(t, &was)| t.asleep == was)
    }

    /// Each tree's link group: trees joined by couplings, ropes and loop joints alone.
    fn link_groups(&self) -> Vec<usize> {
        self.islands_joined(|_, _| false)
    }

    /// The trees of each contact pair the narrow phase keeps (pushing, or within its speculative margin), two trees,
    /// one of them awake now: a pair of sleepers is not read. Each with which side, if either, rests on the other: its
    /// normal impulses push the upper side up, against gravity (`Some(true)`: the first rests on the second).
    fn awake_pairs(&self) -> Vec<(usize, usize, Option<bool>)> {
        let awake = |t: usize| self.trees.get(t).is_some_and(|t| !t.asleep);
        let up = -self.settings.gravity;
        self.contacts
            .pairs()
            .par_iter()
            .with_min_len(PAIRS_A_TASK)
            .filter_map(|pair| {
                let (ta, tb) = (self.tree_of(pair.a)?, self.tree_of(pair.b)?);
                // The vertical push on b (normals from a to b).
                let lift: f64 = self.contacts.points_of(pair).iter().map(|p| p.lambda_n * p.normal.dot(up)).sum();
                let rests = (lift != 0.0).then_some(lift < 0.0);
                (ta != tb && (awake(ta) || awake(tb))).then_some((ta, tb, rests))
            })
            .collect()
    }

    /// The sleep update over the `dt` since the last. Each pass over the trees runs on the thread pool, and only flags
    /// are gathered, in order.
    pub(super) fn update_sleep(&mut self, dt: f64) {
        // Each awake tree's fastest point: moving, or still enough to count towards sleep, and whether the
        // island-less pass below would change it (a still time to reset, or no links and awake). A packed tree's were
        // found as the step's end wrote it (`lone_finish`), and nothing has touched it since; the others' are here.
        // Then each awake tree that has gone past its range since its window started starts it again, after its
        // stillness was read against the old one. All in one go through the trees, whose links it reads three times.
        let pre = core::mem::take(&mut self.lone.speeds);
        let (index, grain) = (&self.lone.index, self.trees_a_task(LINKS_A_TASK));
        let seen: Vec<Seen> = through(&mut self.trees, (grain, &self.lone.general_trees), |ti, t| {
            let (fast, stale) = match (index.get(ti), pre.get(ti)) {
                (Some(&i), Some(&known)) if i != kn_constraint::STILL => known,
                _ => speed(t),
            };
            let strays = fast == Some(false) && !kn_articulation::in_strict_range(t);
            if !t.asleep {
                kn_articulation::renew(t, kn_units::Seconds::new(dt));
            }
            Seen { fast, stale, strays }
        });
        self.lone.speeds = pre;
        // A driven tree is still only if its points stayed within the sleep range over its window, read against the
        // old one as its speed was: a drive can move it slower than the sleep speed for longer than the sleep time.
        let mut fast: Vec<Option<bool>> = seen.iter().map(|s| s.fast).collect();
        // So can a row that holds a rate: a jack's, a winch's. Asked only where some tree is slow and strays.
        if seen.iter().any(|s| s.strays) {
            let driven = self.lone.roster.driven.iter().filter_map(|&ji| self.joints.get(ji)).filter_map(|j| {
                let drives = j.drive != 0.0 || j.drive_damping != 0.0;
                match j.place {
                    kn_articulation::JointPlace::Tree { tree, .. } if drives => Some(tree),
                    _ => None,
                }
            });
            let rated = self.lone.roster.rated.iter().flat_map(|&ei| self.trees_under(ei).into_iter().flatten());
            for tree in driven.chain(rated) {
                if let (Some(f @ Some(false)), Some(true)) = (fast.get_mut(tree), seen.get(tree).map(|s| s.strays)) {
                    *f = Some(true);
                }
            }
        }
        // Every awake tree moving: none falls asleep (a settling pile's first steps). A tree of no links has nothing
        // moving it and sleeps.
        if fast.iter().flatten().all(|&f| f) {
            if seen.iter().any(|s| s.stale) {
                self.trees.par_iter_mut().with_min_len(TREES_A_TASK).for_each(|t| {
                    if t.links.is_empty() {
                        sleep(t);
                    } else if !t.asleep {
                        t.still_time = 0.0;
                    }
                });
            }
            self.trees_counted = self.trees.len();
            let links = self.trees.par_iter_mut().zip(&fast).with_min_len(TREES_A_TASK).map(|(t, f)| {
                (t.poked, t.touched) = (false, false);
                if f.is_some() { t.links.len() } else { 0 }
            });
            self.awake_links = links.sum();
            self.blocking_last = fast.iter().map(|f| f.is_some()).collect();
            return;
        }
        phase("sleep.local", || self.sleep_local(dt, &fast));
    }

    /// The sleep update's decision: `fast` is each tree's speed test (`None` asleep or empty).
    fn sleep_local(&mut self, dt: f64, fast: &[Option<bool>]) {
        let n = self.trees.len();
        let awake = |t: usize| fast.get(t).is_some_and(Option::is_some);
        // A link group with a blocking tree blocks whole: its trees move together. The groups change only with an
        // edit of the structure (a joint, a coupling, a rope, a split): kept until the next.
        let groups = match self.active.groups.take() {
            Some((at, groups)) if at == self.touching() => groups,
            _ => self.link_groups(),
        };
        let mut group_blocks = vec![false; n];
        for (t, (&g, tree)) in groups.iter().zip(&self.trees).enumerate() {
            let own = fast.get(t).copied().flatten().is_some_and(|f| f || tree.poked);
            if own && let Some(x) = group_blocks.get_mut(g) {
                *x = true;
            }
        }
        let blocking: Vec<bool> = (0..n)
            .map(|t| awake(t) && groups.get(t).and_then(|&g| group_blocks.get(g)).copied().unwrap_or(false))
            .collect();
        let is_blocking = |t: usize| blocking.get(t).copied().unwrap_or(false);
        let pairs = self.awake_pairs();
        let mut held = blocking.clone();
        for &(a, b, _) in &pairs {
            for (me, other) in [(a, b), (b, a)] {
                if is_blocking(other)
                    && awake(me)
                    && let Some(h) = held.get_mut(me)
                {
                    *h = true;
                }
            }
        }
        // Which trees something acted on, for the profile's reasons: the pass below clears the flags.
        let poked: Vec<bool> =
            if kn_math::profile::ENABLED { self.trees.iter().map(|t| t.poked).collect() } else { Vec::new() };
        // Each awake tree's own still time: reset while it is held (blocking or next to a blocker), else counted.
        self.trees.par_iter_mut().zip(&held).enumerate().with_min_len(TREES_A_TASK).for_each(|(t, (tree, &h))| {
            tree.poked = false;
            tree.touched = false;
            if awake(t) {
                tree.still_time = if h { 0.0 } else { tree.still_time + dt };
            }
        });
        // A link group is ready when every awake tree in it has been still for the sleep time. A drive does not keep
        // it awake by itself: a still tree under a steady drive is at rest, and a changed drive wakes it
        // (`World::set_joint_drive`; `tyres-tracks-rail.md` §4.2, step 6).
        let mut ready = vec![true; n];
        for (t, tree) in self.trees.iter().enumerate() {
            if awake(t)
                && tree.still_time < SLEEP_TIME
                && let Some(r) = groups.get(t).and_then(|&g| ready.get_mut(g))
            {
                *r = false;
            }
        }
        let before_mass = kn_math::profile::ENABLED.then(|| ready.clone());
        self.mass_rule(&pairs, &groups, &mut ready, &awake);
        if let Some(before) = before_mass {
            self.count_awake((fast, &poked), (&blocking, &held), &groups, (&before, &ready), &pairs);
        }
        let (count, fell) = self
            .trees
            .par_iter_mut()
            .zip(&groups)
            .with_min_len(TREES_A_TASK)
            .map(|(t, &g)| {
                let falls = !t.asleep && (t.links.is_empty() || ready.get(g).copied().unwrap_or(false));
                if falls {
                    sleep(t);
                }
                (if t.asleep { 0 } else { t.links.len() }, falls)
            })
            .reduce(|| (0, false), |a, b| (a.0 + b.0, a.1 || b.1));
        self.awake_links = count;
        self.blocking_last = blocking;
        // A tree fallen asleep has its velocities zeroed: the packed state no longer matches it, nor do the rates its
        // rows last read.
        if fell {
            self.lone.resident = false;
            self.still_rows();
        }
        self.trees_counted = n;
        self.active.groups = Some((self.touching(), groups));
    }

    /// Every external row whose trees are all asleep reads no rate: its sides no longer move (`kn_articulation::sleep`
    /// zeroed them), while the rate it kept was the last substep's, before they slept. Its load is kept, to start the
    /// solve from when they wake.
    fn still_rows(&mut self) {
        let asleep: Vec<bool> = (0..self.externals.len())
            .map(|ei| self.trees_under(ei).into_iter().flatten().all(|t| self.trees.get(t).is_some_and(|x| x.asleep)))
            .collect();
        for (e, still) in self.externals.iter_mut().zip(asleep) {
            if still {
                e.rate = 0.0;
            }
        }
    }

    /// Hands the profile why each awake tree stays awake at this update (`kn_math::profile`): moving or acted on, in
    /// a link group with such a tree, held beside one, counting its still time, its group not ready for another
    /// tree's still time, or kept by the mass rule (resting on an awake tree, or lighter beside one).
    fn count_awake(
        &self,
        (fast, poked): (&[Option<bool>], &[bool]),
        (blocking, held): (&[bool], &[bool]),
        groups: &[usize],
        (before, ready): (&[bool], &[bool]),
        pairs: &[(usize, usize, Option<bool>)],
    ) {
        let awake = |t: usize| fast.get(t).is_some_and(Option::is_some);
        let mut on_awake = vec![false; self.trees.len()];
        for &(a, b, rests) in pairs {
            for (me, other, on) in [(a, b, rests == Some(true)), (b, a, rests == Some(false))] {
                if on
                    && awake(other)
                    && let Some(x) = on_awake.get_mut(me)
                {
                    *x = true;
                }
            }
        }
        let mut why = [0u64; 7];
        for (t, tree) in self.trees.iter().enumerate() {
            let Some(f) = fast.get(t).copied().flatten() else { continue };
            let at = |v: &[bool], i: usize| v.get(i).copied().unwrap_or(false);
            let g = groups.get(t).copied().unwrap_or(t);
            let k = if f || at(poked, t) {
                0
            } else if at(blocking, t) {
                1
            } else if at(held, t) {
                2
            } else if tree.still_time < SLEEP_TIME {
                3
            } else if !at(before, g) {
                4
            } else if !at(ready, g) && at(&on_awake, t) {
                5
            } else if !at(ready, g) {
                6
            } else {
                continue;
            };
            if let Some(w) = why.get_mut(k) {
                *w += 1;
            }
        }
        let names = [
            "moving or acted on",
            "group moving",
            "held by a mover",
            "counting",
            "group not ready",
            "resting on an awake tree",
            "lighter beside an awake tree",
        ];
        for (name, n) in names.iter().zip(why) {
            kn_math::profile::count(&format!("sleep: awake, {name}"), n);
        }
    }

    /// A sleeping tree is a wall to an awake neighbour: true enough of a heavier sleeper, not of a lighter one, which
    /// the neighbour would push (a fuzzed pile's 0.3 kg box asleep under a 2.5 t block flung its neighbours to
    /// 400 m/s). So a tree falls asleep beside an awake one only if it is at least as heavy, or that one falls asleep
    /// with it: found to a fixed point, each pass in pair order. Nor does a tree fall asleep resting on an awake one,
    /// however heavy: asleep, its weight no longer loads its support, which is pushed only where it presses into it
    /// (a 50 kg box asleep on the end of an awake 20 kg see-saw held that end up as a wall, and the see-saw never
    /// tipped towards it; round 22, #95). Any upward push counts: an awake neighbour carrying any part of its weight.
    fn mass_rule(
        &self,
        pairs: &[(usize, usize, Option<bool>)],
        groups: &[usize],
        ready: &mut [bool],
        awake: &impl Fn(usize) -> bool,
    ) {
        let mass: Vec<f64> =
            self.trees.par_iter().with_min_len(TREES_A_TASK).map(|t| t.links.iter().map(|l| l.mass).sum()).collect();
        let weight = |t: usize| mass.get(t).copied().unwrap_or(0.0);
        let falls =
            |t: usize, ready: &[bool]| awake(t) && groups.get(t).and_then(|&g| ready.get(g)).copied().unwrap_or(false);
        loop {
            let mut changed = false;
            for &(a, b, rests) in pairs {
                for (me, other, on) in [(a, b, rests == Some(true)), (b, a, rests == Some(false))] {
                    if falls(me, ready)
                        && awake(other)
                        && !falls(other, ready)
                        && (on || weight(other) > weight(me))
                        && let Some(r) = groups.get(me).and_then(|&g| ready.get_mut(g))
                    {
                        *r = false;
                        changed = true;
                    }
                }
            }
            // Each pass only takes readiness away, so it ends within as many passes as there are groups.
            if !changed {
                break;
            }
        }
    }

    /// Wakes sleeping trees that an awake, moving body touches at its contact faster than [`WAKE_SPEED`], and the
    /// sleepers they push on (one contact, so a blow passes to the supports; beyond that the wake follows motion);
    /// whether it woke any. A touch wakes the tree alone ([`World::wake_islands`] skips it).
    pub(super) fn wake_touched(&mut self) -> bool {
        let world: &Self = self;
        let mut wake: Vec<usize> = world
            .contacts
            .pairs()
            .par_iter()
            .with_min_len(PAIRS_A_TASK)
            .flat_map_iter(|pair| {
                let (na, nb) = (world.now(pair.a), world.now(pair.b));
                [(na, nb, true), (nb, na, false)].into_iter().filter_map(move |(me, other, other_is_b)| {
                    let (me_tree, other_tree) = (me.tree?, other.tree?);
                    // Read by its speed alone: a toucher counting towards sleep (its still time above zero since the
                    // last update) knocked into motion between updates struck sleepers as walls until the next (the
                    // round 21 review, finding 10).
                    if me.awake || !other.awake || world.trees.get(other_tree).is_none() {
                        return None;
                    }
                    // The toucher's speed at its contact points with the sleeper, the most of them: what pushes
                    // through the contact. A tree rocking on its contact turns about it; `v + ω` added a turn rate
                    // to a speed.
                    let pose = other.pose.unwrap_or_default();
                    let speed = world
                        .contacts
                        .points_of(pair)
                        .iter()
                        .map(|p| {
                            let x = pose.transform_point(if other_is_b { p.local_b } else { p.local_a });
                            (other.v + other.w.cross(x - pose.position)).length()
                        })
                        .fold(0.0, kn_math::det::max);
                    (speed > WAKE_SPEED).then_some(me_tree)
                })
            })
            .collect();
        if wake.is_empty() {
            return false;
        }
        wake.sort_unstable();
        wake.dedup();
        let hit = wake.clone();
        let pushed: Vec<usize> = world
            .contacts
            .pairs()
            .par_iter()
            .with_min_len(PAIRS_A_TASK)
            .filter(|pair| world.contacts.points_of(pair).iter().any(|p| p.lambda_n > 0.0))
            .flat_map_iter(|pair| {
                let (ta, tb) = (world.tree_of(pair.a), world.tree_of(pair.b));
                [(ta, tb), (tb, ta)].into_iter().filter_map(|(me, other)| {
                    let (me, other) = (me?, other?);
                    (hit.binary_search(&other).is_ok() && world.trees.get(me).is_some_and(|t| t.asleep)).then_some(me)
                })
            })
            .collect();
        wake.extend(pushed);
        // The machine solver holds a sleeper as rigidly as the ground. A tower's lowest box, knocked out, leant the ones above it against
        // the top two, still asleep, and stuck fast in mid slide; so what rests on the struck wakes with it, whole.
        if self.machine.is_some() {
            let islands = self.islands();
            let struck: Vec<usize> = wake.iter().filter_map(|&t| islands.get(t).copied()).collect();
            let asleep =
                self.trees.iter().zip(&islands).enumerate().filter(|(_, (t, i))| t.asleep && struck.contains(i));
            wake.extend(asleep.map(|(t, _)| t));
        }
        for t in wake {
            if let Some(t) = self.trees.get_mut(t) {
                t.asleep = false;
                t.still_time = 0.0;
                t.touched = true;
            }
        }
        true
    }

    /// Wakes, quietly, each sleeping tree in a pair with an awake tree that blocked at the last update or has been
    /// acted on since; whether it woke any. Its island is not woken with it ([`World::wake_islands`] counts it as
    /// awake all along).
    pub(super) fn wake_quiet(&mut self) -> bool {
        let world: &Self = self;
        let blocks = |t: usize| {
            world
                .trees
                .get(t)
                .is_some_and(|x| !x.asleep && (x.poked || world.blocking_last.get(t).copied().unwrap_or(false)))
        };
        let wake: Vec<usize> = world
            .contacts
            .pairs()
            .par_iter()
            .with_min_len(PAIRS_A_TASK)
            .flat_map_iter(|pair| {
                let (ta, tb) = (world.tree_of(pair.a), world.tree_of(pair.b));
                [(ta, tb), (tb, ta)].into_iter().filter_map(move |(me, other)| {
                    let (me, other) = (me?, other?);
                    (world.trees.get(me).is_some_and(|x| x.asleep) && blocks(other)).then_some(me)
                })
            })
            .collect();
        for &t in &wake {
            if let Some(x) = self.trees.get_mut(t) {
                x.asleep = false;
                x.still_time = 0.0;
            }
        }
        !wake.is_empty()
    }

    /// Wakes every tree whose island has a tree disturbed since the last step: awake now and asleep then (or new),
    /// and not woken by a touch; whether it woke any. A tree awake all along wakes a sleeper only by touching it
    /// ([`World::wake_touched`]) or by moving beside it ([`World::wake_quiet`]). With no tree disturbed, the islands
    /// are not found.
    pub(super) fn wake_islands(&mut self) -> bool {
        let disturbed: Vec<bool> = self
            .trees
            .par_iter()
            .enumerate()
            .with_min_len(TREES_A_TASK)
            .map(|(i, t)| !t.asleep && !t.touched && self.slept.get(i) != Some(&false))
            .collect();
        if !disturbed.iter().any(|&d| d) {
            return false;
        }
        let islands = self.islands();
        let mut awake = vec![false; self.trees.len()];
        for (&island, &d) in islands.iter().zip(&disturbed) {
            if d && let Some(a) = awake.get_mut(island) {
                *a = true;
            }
        }
        // Every tree is visited (a reduction, not `any`, which would stop at the first woken).
        self.trees
            .par_iter_mut()
            .zip(&islands)
            .with_min_len(TREES_A_TASK)
            .map(|(t, &island)| {
                let woken = t.asleep && awake.get(island).copied().unwrap_or(false);
                if woken {
                    t.asleep = false;
                    t.still_time = 0.0;
                }
                woken
            })
            .reduce(|| false, |a, b| a || b)
    }
}
