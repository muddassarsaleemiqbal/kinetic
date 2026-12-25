//! The level checks: by distance with hysteresis, the nearest few full, and the seamless crossings.

use kn_math::{DVec3, det};
use kn_person_motion::gait::Ground;

use super::room::embodied;
use super::{Crowd, RATE};
use crate::crowd::agent::{AgentId, Handoff, Transition};
use crate::lod::Lod;

/// FNV-1a's offset basis and prime (Fowler, Noll & Vo).
const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
/// FNV-1a's prime.
const FNV_PRIME: u64 = 0x0100_0000_01b3;

fn mix(hash: u64, word: u64) -> u64 {
    word.to_le_bytes().iter().fold(hash, |h, b| (h ^ u64::from(*b)).wrapping_mul(FNV_PRIME))
}

impl Crowd {
    /// Each due person's level by distance, the nearest few made full, and the crossings applied in id order.
    pub(super) fn check_levels(
        &mut self,
        observer: DVec3,
        ground: &(impl Ground + Sync),
        changes: &mut Vec<Transition>,
    ) {
        let t = self.time();
        let slot = self.ticks % u64::from(RATE);
        self.pending.clear();
        for (i, a) in self.agents.iter().enumerate() {
            let due = a.lod != Lod::Statistical || u64::try_from(i).is_ok_and(|i| i % u64::from(RATE) == slot);
            if !due {
                continue;
            }
            let state = match (a.lod, self.routes.get(a.plan.route)) {
                (Lod::Statistical, Some(route)) => a.statistical(route, t, |x, z| ground.height(x, z)),
                _ => a.state,
            };
            let d = det::hypot(state.position.x - observer.x, state.position.z - observer.z);
            let level = self.policy.by_distance(a.lod, d);
            self.pending.push((i, level, state, d));
        }
        self.pick_full();
        for k in 0..self.pending.len() {
            if let Some((i, to, before, _)) = self.pending.get(k).copied() {
                let to = self.given_room(i, to, before);
                self.cross(i, to, before, t, ground, changes);
            }
        }
    }

    /// Of everyone within the full band (a full person keeps it to its edge plus the hysteresis, anyone else gains
    /// it only inside the edge less the hysteresis), the nearest `full_count` by distance and then id are full; the
    /// rest are reduced.
    fn pick_full(&mut self) {
        let p = self.policy;
        let mut near: Vec<(f64, usize)> = Vec::new();
        for (k, (i, level, _, d)) in self.pending.iter().enumerate() {
            let current = self.agents.get(*i).map_or(Lod::Statistical, |a| a.lod);
            let edge = if current == Lod::Full { p.full + p.hysteresis } else { p.full - p.hysteresis };
            if matches!(level, Lod::Full | Lod::Reduced) && *d <= edge {
                near.push((*d, k));
            }
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        for (rank, (_, k)) in near.iter().enumerate() {
            if let Some(entry) = self.pending.get_mut(*k) {
                entry.1 = if rank < p.full_count { Lod::Full } else { Lod::Reduced };
            }
        }
    }

    /// Level `to` for person `i`, whose state is `before`, or, where it has a body they have no room for yet, the one
    /// below it that they can have: whoever steps aside, they or the other, they ask again at the next tick.
    fn given_room(&self, i: usize, to: Lod, before: Handoff) -> Lod {
        let from = self.agents.get(i).map_or(Lod::Statistical, |a| a.lod);
        let more = embodied(to) && !embodied(from) || to == Lod::Full && from == Lod::Reduced;
        if !more || self.has_room(i, before.position) {
            to
        } else if embodied(from) {
            from
        } else {
            Lod::Kinematic
        }
    }

    /// Moves person `i`, whose state is `before`, to level `to` at time `t`.
    fn cross(
        &mut self,
        i: usize,
        to: Lod,
        before: Handoff,
        t: f64,
        ground: &impl Ground,
        changes: &mut Vec<Transition>,
    ) {
        let Some(a) = self.agents.get_mut(i) else { return };
        let from = a.lod;
        if from == to {
            return;
        }
        let after = if to == Lod::Statistical {
            match self.routes.get(a.plan.route) {
                Some(route) => {
                    a.demote(route, t, before);
                    a.statistical(route, t, |x, z| ground.height(x, z))
                }
                None => before,
            }
        } else {
            a.state = before;
            a.lod = to;
            before
        };
        changes.push(Transition { id: AgentId(u32::try_from(i).unwrap_or(u32::MAX)), from, to, before, after });
    }

    /// A hash of everyone's level and kept state, for determinism checks.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = mix(FNV_OFFSET, self.ticks);
        for a in &self.agents {
            let level = match a.lod {
                Lod::Full => 0,
                Lod::Reduced => 1,
                Lod::Kinematic => 2,
                Lod::Statistical => 3,
            };
            h = mix(h, level);
            let s = a.state;
            for v in
                [s.position.x, s.position.y, s.position.z, s.velocity.x, s.velocity.y, s.velocity.z, s.heading, s.phase]
            {
                h = mix(h, v.to_bits());
            }
            for w in a.drift.bits() {
                h = mix(h, w);
            }
            h = mix(h, a.since.to_bits());
        }
        h
    }
}
