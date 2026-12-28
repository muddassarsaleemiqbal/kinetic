//! What a contact kept against a sleeper, which is as a wall to who lies on it, is dropped as the sleeper wakes.

use super::World;

impl World {
    /// Drops the kept impulses of every contact between a tree woken since the last step was solved and one that was
    /// awake then (`asleep`: each tree's sleep at the last step's end; a tree added since has kept nothing). Woken from
    /// outside before the step (`World::apply_force`, a drive, a new mass), a tree read as awake to a snapshot taken at
    /// the step's start, and a light box under a plank kept the plank's weight as its warm start and left at 26 m/s
    /// (the round 11 review, finding 1). The awake side was solved against the sleeping one as against a wall
    /// (`Side::Still`): a pair met slower than any wake has no impulse yet and joins no island, so a heavy body that
    /// came to rest on a sleeping light one built its weight and friction against an immovable side. That is no warm
    /// start once both move: a fuzzed pile's 1.6 g foam box, woken under a body with 5.6 kN of friction kept against
    /// it, left at 1,838 m/s. A sleeper's contacts with the ground and with other sleepers were solved with both sides
    /// as they were, and keep theirs.
    pub(super) fn forget_walls(&mut self, asleep: &[bool]) {
        let was = |t: Option<usize>| t.and_then(|t| asleep.get(t).copied());
        let now = |t: Option<usize>| t.and_then(|t| self.trees.get(t)).is_some_and(|t| !t.asleep);
        let walls: Vec<(usize, usize)> = self
            .contacts
            .pairs()
            .iter()
            .filter(|pair| {
                let (ta, tb) = (self.now(pair.a).tree, self.now(pair.b).tree);
                let woken = |t: Option<usize>| was(t) == Some(true) && now(t);
                let awake = |t: Option<usize>| was(t) == Some(false);
                (woken(ta) && awake(tb)) || (woken(tb) && awake(ta))
            })
            .map(|pair| (pair.start(), self.contacts.points_of(pair).len()))
            .collect();
        for (start, n) in walls {
            for p in self.contacts.points_mut().iter_mut().skip(start).take(n) {
                (p.lambda_n, p.mean) = (0.0, kn_contact::Mean::NONE);
                p.lambda_t = [0.0; 2];
            }
        }
    }

    /// Drops the kept impulses of every contact between one of `sleepers` (sorted or not; bodies of a tree that slept
    /// as the last step was solved) and a body whose tree was awake then: they were solved against the sleeper as
    /// against a wall (see [`World::forget_walls`]).
    pub(crate) fn forget_walls_of(&mut self, sleepers: &[usize]) {
        let mut sleepers = sleepers.to_vec();
        sleepers.sort_unstable();
        let asleep = |b: usize| sleepers.binary_search(&b).is_ok();
        let awake_then = |b: usize| self.tree_of(b).and_then(|t| self.slept.get(t)) == Some(&false);
        let walls: Vec<(usize, usize)> = self
            .contacts
            .pairs()
            .iter()
            .filter(|p| (asleep(p.a) && awake_then(p.b)) || (asleep(p.b) && awake_then(p.a)))
            .map(|pair| (pair.start(), self.contacts.points_of(pair).len()))
            .collect();
        for (start, n) in walls {
            for p in self.contacts.points_mut().iter_mut().skip(start).take(n) {
                (p.lambda_n, p.mean) = (0.0, kn_contact::Mean::NONE);
                p.lambda_t = [0.0; 2];
            }
        }
    }
}
