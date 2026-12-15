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
//!   whole link group ready and no drive in it, and beside an awake neighbour only if it is at least as heavy (below).
//!
//! Waking mirrors it. A sleeping tree in a pair with an awake blocking tree is woken *quietly* (it alone: it is held
//! at the next update, so the wake spreads only as far as the motion does). A touch faster than [`WAKE_SPEED`] wakes
//! the touched tree and the sleepers it pushes on. A tree disturbed from sleep from outside (a force, an edit) or
//! added wakes its whole island. A sleeping tree is a wall to an awake neighbour.

use rayon::prelude::*;

use super::World;
use kn_articulation::{sleep, speed};
use kn_body::profile::phase;

/// A tree still for this long (s) falls asleep.
pub(super) const SLEEP_TIME: f64 = 0.5;
/// An awake body touching a sleeping one faster than this at their contact (m/s) wakes it.
const WAKE_SPEED: f64 = 0.1;
/// Trees and pairs a task takes at least: a pass over every tree reads or sets a few flags, and a task of fewer trees
/// cost more to hand over than to run (spike `achain`).
const TREES_A_TASK: usize = 1024;
const PAIRS_A_TASK: usize = 512;

impl World {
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
        let pre = core::mem::take(&mut self.lone.speeds);
        let index = &self.lone.index;
        let (fast, stale): (Vec<Option<bool>>, Vec<bool>) = self
            .trees
            .par_iter()
            .enumerate()
            .with_min_len(TREES_A_TASK)
            .map(|(ti, t)| match (index.get(ti), pre.get(ti)) {
                (Some(&i), Some(&known)) if i != kn_constraint::STILL => known,
                _ => speed(t),
            })
            .unzip();
        self.lone.speeds = pre;
        // Each awake tree that has gone past its range since its window started starts it again here, after its
        // stillness was read against the old one.
        self.trees.par_iter_mut().with_min_len(TREES_A_TASK).for_each(|t| {
            kn_articulation::renew(t, kn_units::Seconds::new(dt));
        });
        // Every awake tree moving: none falls asleep (a settling pile's first steps). A tree of no links has nothing
        // moving it and sleeps.
        if fast.iter().flatten().all(|&f| f) {
            if stale.iter().any(|&s| s) {
                self.trees.par_iter_mut().with_min_len(TREES_A_TASK).for_each(|t| {
                    if t.links.is_empty() {
                        sleep(t);
                    } else if !t.asleep {
                        t.still_time = 0.0;
                    }
                });
            }
            self.awake_links =
                self.trees.iter().zip(&fast).filter(|(_, f)| f.is_some()).map(|(t, _)| t.links.len()).sum();
            self.trees_counted = self.trees.len();
            self.trees.par_iter_mut().with_min_len(TREES_A_TASK).for_each(|t| {
                t.poked = false;
                t.reloaded = false;
                t.touched = false;
            });
            self.blocking_last = fast.iter().map(|f| f.is_some()).collect();
            self.loading_last.clear();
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
            Some((at, groups)) if at == self.structure() => groups,
            _ => self.link_groups(),
        };
        if kn_math::profile::ENABLED {
            let poked = self.trees.iter().zip(fast).filter(|(t, f)| t.poked && f.is_some()).count();
            let poked_still = self.trees.iter().zip(fast).filter(|(t, f)| t.poked && **f == Some(false)).count();
            kn_math::profile::count("diag: poked awake", poked as u64);
            kn_math::profile::count("diag: poked still", poked_still as u64);
            let mut gf = vec![false; n];
            for (t, &g) in groups.iter().enumerate() {
                if fast.get(t).copied().flatten() == Some(true) && let Some(x) = gf.get_mut(g) { *x = true; }
            }
            let by_motion = (0..n).filter(|&t| fast.get(t).copied().flatten().is_some() && groups.get(t).and_then(|&g| gf.get(g)).copied().unwrap_or(false)).count();
            kn_math::profile::count("diag: blocking by motion alone", by_motion as u64);
        }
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
        // A link group whose mass changed (a pour) and that does not move loads what carries it (`loading`).
        let mut group_loads = vec![false; n];
        for (t, (&g, tree)) in groups.iter().zip(&self.trees).enumerate() {
            if awake(t)
                && tree.reloaded
                && let Some(x) = group_loads.get_mut(g)
            {
                *x = true;
            }
        }
        let loading: Vec<bool> = (0..n)
            .map(|t| {
                awake(t)
                    && !is_blocking(t)
                    && groups.get(t).and_then(|&g| group_loads.get(g)).copied().unwrap_or(false)
            })
            .collect();
        let is_loading = |t: usize| loading.get(t).copied().unwrap_or(false);
        let pairs = self.awake_pairs();
        let mut held = blocking.clone();
        for &(a, b, rests) in &pairs {
            for (me, other, other_on_me) in [(a, b, rests == Some(false)), (b, a, rests == Some(true))] {
                if (is_blocking(other) || (other_on_me && is_loading(other)))
                    && awake(me)
                    && let Some(h) = held.get_mut(me)
                {
                    *h = true;
                }
            }
        }
        // Each awake tree's own still time: reset while it is held (blocking or next to a blocker), else counted.
        self.trees.par_iter_mut().zip(&held).enumerate().with_min_len(TREES_A_TASK).for_each(|(t, (tree, &h))| {
            tree.poked = false;
            tree.reloaded = false;
            tree.touched = false;
            if awake(t) {
                tree.still_time = if h { 0.0 } else { tree.still_time + dt };
                // SPIKE floor: every awake tree not held counts as ready.
                if !h && std::env::var_os("KN_FLOOR").is_some() {
                    tree.still_time = SLEEP_TIME;
                }
            }
        });
        // A link group is ready when every awake tree in it has been still for the sleep time and none is driven.
        let mut ready = vec![true; n];
        for (t, tree) in self.trees.iter().enumerate() {
            if awake(t)
                && tree.still_time < SLEEP_TIME
                && let Some(r) = groups.get(t).and_then(|&g| ready.get_mut(g))
            {
                *r = false;
            }
        }
        for k in kn_articulation::drives(&self.joints).keys() {
            if let Some(r) = groups.get(k.0).and_then(|&g| ready.get_mut(g)) {
                *r = false;
            }
        }
        let before_mass = kn_math::profile::ENABLED.then(|| ready.clone());
        if std::env::var_os("KN_FLOOR").is_none() && std::env::var_os("KN_NOMASS").is_none() {
            self.mass_rule(&pairs, &groups, &mut ready, &awake);
        }
        if let Some(before) = before_mass {
            self.count_awake(fast, (&blocking, &held), &groups, (&before, &ready), &pairs);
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
        self.loading_last = loading;
        // A tree fallen asleep has its velocities zeroed: the packed state no longer matches it.
        if fell {
            self.lone.resident = false;
        }
        self.trees_counted = n;
        self.active.groups = Some((self.structure(), groups));
    }

    /// Hands the profile why each awake tree stays awake at this update (`kn_math::profile`): moving or acted on, in
    /// a link group with such a tree, held beside one, counting its still time, its group not ready for another
    /// tree's still time or a drive, or kept by the mass rule (resting on an awake tree, or lighter beside one).
    fn count_awake(
        &self,
        fast: &[Option<bool>],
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
        let mut class = vec![7usize; self.trees.len()];
        for (t, tree) in self.trees.iter().enumerate() {
            let Some(f) = fast.get(t).copied().flatten() else { continue };
            let at = |v: &[bool], i: usize| v.get(i).copied().unwrap_or(false);
            let g = groups.get(t).copied().unwrap_or(t);
            let k = if f || tree.poked {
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
            if k <= 2 {
                let kind = if tree.is_fixed_world() {
                    "fixed-world"
                } else if tree.links.len() > 1 {
                    "articulated"
                } else if tree.links.first().is_some_and(|l| !l.riders.is_empty()) {
                    "composite"
                } else {
                    "single"
                };
                kn_math::profile::count(&format!("diag: class {k} {kind}"), 1);
                let size = groups.iter().filter(|&&x| x == g).count();
                kn_math::profile::count(&format!("diag: class {k} group size"), size as u64);
                let mass: f64 = tree.links.iter().map(|l| l.mass).sum();
                kn_math::profile::count(&format!("diag: class {k} mass kg"), mass as u64);
            }
            if let Some(c) = class.get_mut(t) {
                *c = k;
            }
        }
        // DIAG: contact points and pairs by the more active side's reason (8: a static side).
        let mut pts = [0u64; 8];
        let mut prs = [0u64; 8];
        for pair in self.contacts.pairs() {
            let ca = self.tree_of(pair.a).and_then(|t| class.get(t).copied()).unwrap_or(7);
            let cb = self.tree_of(pair.b).and_then(|t| class.get(t).copied()).unwrap_or(7);
            let k = ca.min(cb);
            if k < 7 {
                if let Some(p) = pts.get_mut(k) {
                    *p += self.contacts.points_of(pair).len() as u64;
                }
                if let Some(p) = prs.get_mut(k) {
                    *p += 1;
                }
            }
            let np = self.contacts.points_of(pair).len();
            if ca < 7 || cb < 7 {
                kn_math::profile::count(&format!("diag: pairs with {np} points"), 1);
                let normals = {
                    let mut v: Vec<kn_math::DVec3> = Vec::new();
                    for q in self.contacts.points_of(pair) {
                        if !v.contains(&q.normal) {
                            v.push(q.normal);
                        }
                    }
                    v.len()
                };
                kn_math::profile::count(&format!("diag: pairs with {normals} normals"), 1);
            }
            let quiet = |c: usize| c >= 3;
            if quiet(ca) && quiet(cb) && (ca < 7 || cb < 7) {
                kn_math::profile::count("diag: quiet-quiet points", self.contacts.points_of(pair).len() as u64);
                if ca < 7 && cb < 7 {
                    kn_math::profile::count("diag: quiet-quiet both awake points", self.contacts.points_of(pair).len() as u64);
                } else if self.tree_of(pair.a).is_none() || self.tree_of(pair.b).is_none() {
                    kn_math::profile::count("diag: quiet-static points", self.contacts.points_of(pair).len() as u64);
                }
            }
        }
        for (k, (p, r)) in pts.iter().zip(prs).enumerate() {
            kn_math::profile::count(&format!("diag: points by class {k}"), *p);
            kn_math::profile::count(&format!("diag: pairs by class {k}"), r);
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
        // A loading tree (its mass changing, not moving) wakes what it rests on and what is lighter than it: the
        // sleepers the mass rule would not have let fall asleep beside it.
        let loads = |t: usize| {
            world.trees.get(t).is_some_and(|x| !x.asleep) && world.loading_last.get(t).copied().unwrap_or(false)
        };
        let mass = |t: usize| world.trees.get(t).map_or(0.0, |x| x.links.iter().map(|l| l.mass).sum::<f64>());
        let up = -world.settings.gravity;
        let wake: Vec<usize> = world
            .contacts
            .pairs()
            .par_iter()
            .with_min_len(PAIRS_A_TASK)
            .flat_map_iter(|pair| {
                let (ta, tb) = (world.tree_of(pair.a), world.tree_of(pair.b));
                // The vertical push on b (normals from a to b): below zero, a rests on b.
                let lift = || -> f64 {
                    world.contacts.points_of(pair).iter().map(|p| p.lambda_n * p.normal.dot(up)).sum()
                };
                [(ta, tb, true), (tb, ta, false)].into_iter().filter_map(move |(me, other, me_is_a)| {
                    let (me, other) = (me?, other?);
                    if me == other || !world.trees.get(me).is_some_and(|x| x.asleep) {
                        return None;
                    }
                    let other_on_me = || if me_is_a { lift() > 0.0 } else { lift() < 0.0 };
                    let wakes = blocks(other) || (loads(other) && (mass(me) < mass(other) || other_on_me()));
                    wakes.then_some(me)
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
