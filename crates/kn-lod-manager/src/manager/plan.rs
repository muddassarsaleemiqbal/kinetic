//! An evaluation's plan: pins, the bands' proposals, the budget's fill and its immediate demotions.

use kn_lod_core::{MAX_PINS, PROMOTION_FILL, PinKind, SimEntityId, SimLod, WorkUnits};

use super::{Inputs, Manager, Plan, Slot, needs_prep};
use crate::bands::{EDGES, cap, evict_edge, ideal, natural, prefetch_edge};
use crate::queue::{Change, Urgency};
use crate::score::{Seen, priority};

impl Manager {
    /// The plan for this evaluation, with `inputs` sorted by entity.
    pub(super) fn plan(&self, tick: u64, anchor: [i64; 3], inputs: &[(SimEntityId, Inputs)]) -> Plan {
        let (mut prefetch, mut evicted) = (Vec::new(), Vec::new());
        let mut slots: Vec<Slot> = Vec::with_capacity(self.entries.len());
        for (index, e) in self.entries.iter().enumerate() {
            let Ok(at) = inputs.binary_search_by_key(&e.id, |(id, _)| *id) else { continue };
            let Some((_, i)) = inputs.get(at) else { continue };
            let p = priority(anchor, &i.seen);
            slots.push(Slot {
                index,
                input: at,
                priority: p,
                pinned: false,
                route: i.route,
                to: e.current,
                urgency: Urgency::Now,
            });
        }
        // At most four pinned, the nearest first.
        let mut pinned: Vec<(u32, SimEntityId, usize)> = slots
            .iter()
            .enumerate()
            .filter_map(|(k, s)| {
                let e = self.entries.get(s.index)?;
                let (_, i) = inputs.get(s.input)?;
                i.pins.any().then_some((s.priority, e.id, k))
            })
            .collect();
        pinned.sort_unstable();
        for &(_, _, k) in pinned.iter().take(MAX_PINS) {
            if let Some(s) = slots.get_mut(k) {
                s.pinned = true;
            }
        }
        for s in &mut slots {
            let Some(e) = self.entries.get(s.index) else { continue };
            let Some((_, i)) = inputs.get(s.input) else { continue };
            (s.to, s.urgency) = self.propose(e, s, i, tick);
            let ready = if e.prepared <= SimLod::Reduced { SimLod::Full } else { e.prepared };
            if s.urgency != Urgency::Now && s.to < e.current && needs_prep(e.current, s.to) {
                // Held at what is ready until the build is taken up; a gauge's or a camera's pin too, which promotes from a
                // prepared tier (`lod.md` §3.1).
                if s.to < ready {
                    prefetch.push((e.id, s.to.max(SimLod::Reduced)));
                    s.to = ready.max(s.to);
                }
            }
            // Start the build for the next finer tier as the entity nears its band.
            if let Some(finer) = e.current.finer()
                && needs_prep(e.current, finer)
                && finer < ready
                && EDGES.get(finer.index()).is_some_and(|&edge| s.priority <= prefetch_edge(edge))
                && !prefetch.iter().any(|(id, _)| *id == e.id)
            {
                prefetch.push((e.id, finer));
            }
            // What was built for it as it came near, and it went by. A look away lets nothing go.
            let built = e.prepared.max(SimLod::Reduced);
            let looked_at = || priority(anchor, &Seen { in_frustum: true, ..i.seen });
            if !s.pinned
                && e.current != SimLod::Asleep
                && built < e.current
                && EDGES.get(built.index()).is_some_and(|&edge| looked_at() > evict_edge(edge))
            {
                evicted.push(e.id);
            }
        }
        self.fit(&mut slots);
        let changes = slots
            .iter()
            .filter_map(|s| {
                let e = self.entries.get(s.index)?;
                (s.to != e.current).then(|| {
                    let steps = u64::try_from(s.to.index().abs_diff(e.current.index())).unwrap_or(1);
                    Change {
                        entity: e.id,
                        from: e.current,
                        to: s.to,
                        urgency: s.urgency,
                        priority: if s.pinned { 0 } else { s.priority },
                        cost: WorkUnits(e.switch.0.saturating_mul(steps)),
                    }
                })
            })
            .collect();
        Plan { changes, prefetch, evicted }
    }

    /// Where one entity wants to go, and how urgently.
    fn propose(&self, e: &super::Entry, s: &Slot, i: &Inputs, tick: u64) -> (SimLod, Urgency) {
        if i.asleep {
            return (SimLod::Asleep, Urgency::Now);
        }
        if s.pinned {
            let urgent = i.pins.kind() == PinKind::Synchronous || e.current == SimLod::Asleep;
            return (SimLod::Full, if urgent { Urgency::Now } else { Urgency::Promotion });
        }
        if e.current == SimLod::Asleep {
            return (natural(s.priority, s.route), Urgency::Now);
        }
        let to = ideal(cap(e.current, s.route), s.priority, s.route, tick.saturating_sub(e.since));
        let urgency = if to < e.current {
            Urgency::Promotion
        } else if to > e.current {
            Urgency::Demotion
        } else {
            Urgency::Now
        };
        (to, urgency)
    }

    /// Keeps the plan within the budget: the pinned and urgent first, then promotions nearest first while the total
    /// stays within [`PROMOTION_FILL`] of the cap; then, if the total is over the cap, immediate demotions from the
    /// farthest unpinned entity inward, one tier at a time, LOD0 to LOD1 first, then LOD1 to LOD2, then LOD2 to LOD3.
    fn fit(&self, slots: &mut [Slot]) {
        let cost = |s: &Slot, tier: SimLod| self.entries.get(s.index).map_or(WorkUnits(0), |e| e.costs.at(tier));
        let current = |s: &Slot| self.entries.get(s.index).map_or(s.to, |e| e.current);
        let mut total = WorkUnits(0);
        // The nearest first; of two as near, the one of the lower id, as the slots stand by id.
        let mut order: Vec<(u32, usize)> = slots.iter().enumerate().map(|(k, s)| (s.priority, k)).collect();
        order.sort_unstable();
        for s in slots.iter() {
            let held = if s.to < current(s) && !s.pinned && s.urgency != Urgency::Now { current(s) } else { s.to };
            total += cost(s, held);
        }
        let fill = WorkUnits(self.budget.0 / 100 * PROMOTION_FILL);
        for &(_, k) in &order {
            let Some(s) = slots.get_mut(k) else { continue };
            let now = current(s);
            if s.to >= now || s.pinned || s.urgency == Urgency::Now {
                continue;
            }
            let more = cost(s, s.to) - cost(s, now);
            if total + more <= fill {
                total += more;
            } else {
                s.to = now;
            }
        }
        for (from, to) in
            [(SimLod::Full, SimLod::Reduced), (SimLod::Reduced, SimLod::Lumped), (SimLod::Lumped, SimLod::Statistical)]
        {
            for &(_, k) in order.iter().rev() {
                if total <= self.budget {
                    return;
                }
                let Some(s) = slots.get_mut(k) else { continue };
                if s.pinned || s.to != from || (to == SimLod::Statistical && !s.route) {
                    continue;
                }
                total = total - (cost(s, from) - cost(s, to));
                s.to = to;
                s.urgency = Urgency::Now;
            }
        }
    }
}
