//! The manager's rules against hand figures (`lod.md` §7.3, 1j.1's exit tests).

use std::time::Duration;

use kn_lod_core::{PinMask, SimEntityId, SimLod, TierCosts, WorkUnits};

use crate::{Inputs, Manager, PrepKind, PrepPool, Seen, Urgency, priority};

/// An entity `x` mm from the player along x, in the frustum, 3 m across, standing.
fn at(x: i64) -> Inputs {
    Inputs {
        seen: Seen { position: [x, 0, 0], radius: 3000, in_frustum: true, ..Seen::default() },
        ..Inputs::default()
    }
}

/// Costs a frame at each tier, finest first.
fn costs(full: u64) -> (TierCosts, WorkUnits) {
    let w = WorkUnits;
    (TierCosts([w(full), w(full / 3), w(full / 20), w(1), w(0)]), w(300))
}

#[test]
fn the_priority_is_the_hand_figure() {
    let seen = Seen { position: [30_000, 40_000, 0], radius: 3000, in_frustum: true, ..Seen::default() };
    // 50 m away, every weight 1.0.
    assert_eq!(priority([0; 3], &seen), 50_000);
    // Behind the camera: 50,000 × 1024 / 563, to the millimetre below.
    assert_eq!(priority([0; 3], &Seen { in_frustum: false, ..seen }), 90_941);
    // Closing at 30 m/s: the approach weight 1.5.
    assert_eq!(priority([0; 3], &Seen { closing: 30_000, ..seen }), 33_333);
    // Twice as large: 25 m.
    assert_eq!(priority([0; 3], &Seen { radius: 6000, ..seen }), 25_000);
}

#[test]
fn the_order_and_the_changes_do_not_depend_on_the_inputs_order() {
    let run = |reversed: bool| {
        let mut m = Manager::new(WorkUnits(20_000));
        let mut inputs = Vec::new();
        for k in 0..40u64 {
            m.add(SimEntityId(k), costs(1000), SimLod::Lumped);
            m.prepared(SimEntityId(k), SimLod::Full);
            // Pairs at the same distance: the id breaks the tie.
            inputs.push((SimEntityId(k), at(10_000 + 1000 * i64::try_from(k / 2).unwrap_or(0))));
        }
        if reversed {
            inputs.reverse();
        }
        m.evaluate(4, [0; 3], &inputs)
    };
    assert_eq!(run(false), run(true));
}

#[test]
fn an_entity_hovering_at_an_edge_does_not_thrash() {
    let id = SimEntityId(1);
    let mut m = Manager::new(WorkUnits(100_000));
    m.add(id, costs(1000), SimLod::Full);
    // 32 m: past the 30 m promote edge but inside the 37.5 m demote edge, for ten seconds: it stays at LOD0.
    for tick in (0..2400).step_by(4) {
        let _ = m.evaluate(tick, [0; 3], &[(id, at(32_000))]);
        assert_eq!(m.tier(id), Some(SimLod::Full));
    }
    // 40 m, past the demote edge: it waits out its 2 s dwell from its last change, then demotes one tier.
    let mut m = Manager::new(WorkUnits(100_000));
    m.add(id, costs(1000), SimLod::Full);
    let _ = m.evaluate(0, [0; 3], &[(id, at(32_000))]);
    let _ = m.evaluate(476, [0; 3], &[(id, at(40_000))]);
    assert_eq!(m.tier(id), Some(SimLod::Full));
    let e = m.evaluate(480, [0; 3], &[(id, at(40_000))]);
    assert_eq!(m.tier(id), Some(SimLod::Reduced));
    assert!(e.taken.iter().all(|c| c.urgency == Urgency::Demotion));
    // Back at 29 m it promotes at once: LOD1 to LOD0 needs nothing built.
    let _ = m.evaluate(484, [0; 3], &[(id, at(29_000))]);
    assert_eq!(m.tier(id), Some(SimLod::Full));
}

#[test]
fn past_the_budget_the_farthest_demote_at_once() {
    // Three at LOD0 costing 10,000 each against a 25,000 cap: the farthest goes to LOD1 now (10,000 → 3,333),
    // leaving 23,333.
    let mut m = Manager::new(WorkUnits(25_000));
    let ids = [SimEntityId(1), SimEntityId(2), SimEntityId(3)];
    for id in ids {
        m.add(id, costs(10_000), SimLod::Full);
    }
    let inputs: Vec<_> = ids.iter().zip([5_000, 10_000, 15_000]).map(|(&id, x)| (id, at(x))).collect();
    let e = m.evaluate(4, [0; 3], &inputs);
    assert_eq!(m.tier(SimEntityId(3)), Some(SimLod::Reduced));
    assert_eq!(m.tier(SimEntityId(1)), Some(SimLod::Full));
    assert_eq!(e.total, WorkUnits(23_333));
    assert!(e.taken.iter().all(|c| c.urgency == Urgency::Now));
}

#[test]
fn at_most_four_are_pinned_and_a_synchronous_pin_promotes_at_once() {
    let mut m = Manager::new(WorkUnits(1_000_000));
    let mut inputs = Vec::new();
    for k in 0..6u64 {
        m.add(SimEntityId(k), costs(1000), SimLod::Lumped);
        // Far out, unprepared, each with a contact pin: only the four nearest are held at LOD0, and at once.
        let i = Inputs { pins: PinMask::CONTACT_PROXIMITY, ..at(200_000 + 1000 * i64::try_from(k).unwrap_or(0)) };
        inputs.push((SimEntityId(k), i));
    }
    let _ = m.evaluate(4, [0; 3], &inputs);
    let full = (0..6).filter(|&k| m.tier(SimEntityId(k)) == Some(SimLod::Full)).count();
    assert_eq!(full, 4);
    assert_eq!(m.tier(SimEntityId(5)), Some(SimLod::Lumped));
}

/// A camera turned on a machine a long way off has it built first, off the simulation's threads, and at full detail as soon
/// as that is taken up.
#[test]
fn a_cameras_pin_waits_for_the_build() {
    let id = SimEntityId(1);
    let mut m = Manager::new(WorkUnits(10_000));
    m.add(id, costs(6_000), SimLod::Lumped);
    let filmed = [(id, Inputs { pins: PinMask::CAMERA_FOCUS_ZOOM, ..at(250_000) })];
    let e = m.evaluate(4, [0; 3], &filmed);
    assert_eq!((e.prefetch, m.tier(id)), (vec![(id, SimLod::Reduced)], Some(SimLod::Lumped)));
    m.prepared(id, SimLod::Reduced);
    let _ = m.evaluate(16, [0; 3], &filmed);
    assert_eq!(m.tier(id), Some(SimLod::Full));
}

#[test]
fn a_build_is_taken_up_at_its_tick_whatever_its_workers_speed() {
    let run = |threads: usize| {
        let mut pool: PrepPool<u64> = PrepPool::new(threads);
        let mut seen = Vec::new();
        for tick in 0..200u64 {
            if tick % 7 == 0 {
                let k = tick / 7;
                // Slow, uneven workers: up to 30 ms, longer than the 12-tick lead at 240 Hz in wall time.
                let nap = Duration::from_millis((k * 37) % 31);
                let _ = pool.ask(SimEntityId(k), PrepKind::Standard, tick, move || {
                    std::thread::sleep(nap);
                    k * k
                });
            }
            for (job, result) in pool.take_up(tick) {
                assert_eq!(job.take_up, job.id * 7 + 12, "never taken before its tick");
                seen.push((tick, job.id, result));
            }
        }
        seen
    };
    // Four slow workers and none (each job run where it was asked) give the same results at the same ticks.
    assert_eq!(run(4), run(0));
}

#[test]
fn a_promotion_waits_for_its_build_and_fills_only_ninety_per_cent() {
    let id = SimEntityId(1);
    let mut m = Manager::new(WorkUnits(10_000));
    m.add(id, costs(6_000), SimLod::Lumped);
    // At 20 m it wants LOD0, but its full model is not built: it asks for the build and stays at LOD2.
    let e = m.evaluate(4, [0; 3], &[(id, at(20_000))]);
    assert_eq!(e.prefetch, vec![(id, SimLod::Reduced)]);
    assert_eq!(m.tier(id), Some(SimLod::Lumped));
    // Built, it promotes: LOD0's 6,000 sits within 90 % of 10,000.
    m.prepared(id, SimLod::Reduced);
    let _ = m.evaluate(8, [0; 3], &[(id, at(20_000))]);
    assert_eq!(m.tier(id), Some(SimLod::Full));
    // A second one, as near and as costly, would take the total to 12,000, past the 9,000 promotions may fill: it
    // stays where it is.
    let other = SimEntityId(2);
    m.add(other, costs(6_000), SimLod::Lumped);
    m.prepared(other, SimLod::Reduced);
    let _ = m.evaluate(12, [0; 3], &[(id, at(20_000)), (other, at(21_000))]);
    assert_eq!(m.tier(other), Some(SimLod::Lumped));
}

/// A manager restored from what another kept, with the same entities registered, answers every later evaluation as that
/// one does: the dwell it was part way through runs on. One with other entities is refused.
#[test]
fn what_was_built_for_one_who_went_by_is_let_go() {
    let id = SimEntityId(1);
    let mut m = Manager::new(WorkUnits(100_000));
    m.add(id, costs(1000), SimLod::Statistical);
    let on_road = |x: i64, looks: bool| {
        let i = at(x);
        (id, Inputs { route: true, seen: Seen { in_frustum: looks, ..i.seen }, ..i })
    };
    // At 500 m its build starts, inside the 520 m ring, and is taken up.
    assert_eq!(m.evaluate(4, [0; 3], &[on_road(500_000, true)]).prefetch, vec![(id, SimLod::Lumped)]);
    m.prepared(id, SimLod::Lumped);
    // Out to 640 m, and looked away from, it is kept; past 650 m it is let go, once.
    assert!(m.evaluate(8, [0; 3], &[on_road(640_000, false)]).evicted.is_empty());
    assert_eq!(m.evaluate(12, [0; 3], &[on_road(660_000, true)]).evicted, vec![id]);
    assert!(m.evaluate(16, [0; 3], &[on_road(660_000, true)]).evicted.is_empty());
    // Coming near again, it is built again.
    assert_eq!(m.evaluate(20, [0; 3], &[on_road(500_000, true)]).prefetch, vec![(id, SimLod::Lumped)]);
}

#[test]
fn a_restored_manager_goes_on_as_the_one_it_was_kept_from() {
    let fresh = || {
        let mut m = Manager::new(WorkUnits(100_000));
        m.add(SimEntityId(1), costs(1000), SimLod::Full);
        m.add(SimEntityId(2), costs(1000), SimLod::Lumped);
        m
    };
    let inputs = [(SimEntityId(1), at(40_000)), (SimEntityId(2), at(50_000))];
    let mut kept_from = fresh();
    for tick in (0..400).step_by(4) {
        let _ = kept_from.evaluate(tick, [0; 3], &inputs);
    }
    let mut restored = fresh();
    assert!(restored.restore(&kept_from.kept()));
    let mut changes = 0;
    for tick in (400..2_000).step_by(4) {
        let went = kept_from.evaluate(tick, [0; 3], &inputs);
        assert_eq!(went, restored.evaluate(tick, [0; 3], &inputs), "tick {tick}");
        changes += went.taken.len();
    }
    assert!(changes > 0, "nothing changed after the save, so it shows nothing");
    assert_eq!(kept_from.kept(), restored.kept());
    let mut other = Manager::new(WorkUnits(100_000));
    other.add(SimEntityId(3), costs(1000), SimLod::Full);
    assert!(!other.restore(&kept_from.kept()));
}
