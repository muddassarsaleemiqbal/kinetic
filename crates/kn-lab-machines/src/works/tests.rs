//! That every machine whose shaft turns shows it in its works, and that its works stay the same pieces while they move.

use super::*;
use crate::sim::Act;

/// Every station of benches 1 to 4: started and run half a second, its works before and after one more beat are the same pieces,
/// and where a dial turns, or a ram or a load goes, pieces of them have moved.
#[test]
fn what_turns_in_a_machine_turns_in_its_works() {
    let mut turning = 0;
    for (bench, stations) in [(1, 4), (2, 5), (3, 7), (4, 13)] {
        let mut lab = Lab::new();
        let _ = lab.act(Act::Bench(bench));
        lab.build();
        for station in 0..stations {
            if station > 0 {
                let _ = lab.act(Act::NextStation);
                lab.build();
            }
            let _ = lab.act(Act::Start);
            let _ = lab.act(Act::LoadUp);
            for _ in 0..30 {
                lab.frame();
            }
            let before = works(&lab, 1e-3);
            lab.frame();
            let after = works(&lab, 1e-3);
            let same = before.iter().zip(&after).all(|(a, b)| a.shape == b.shape && a.paint == b.paint);
            assert!(before.len() == after.len() && same, "bench {bench}, station {station}");
            let moved = before.iter().zip(&after).filter(|(a, b)| a.at.position != b.at.position).count();
            let turns = dials(&lab).iter().any(|d| d.rpm.abs() > 5.0);
            if turns && !before.is_empty() {
                assert!(moved > 0, "bench {bench}, station {station}: {} pieces and none moves", before.len());
                turning += 1;
            }
        }
    }
    assert!(turning >= 18, "only {turning} stations turned");
}

/// The hoist's rope is the length its drum has let out: from the drum's side to the hook, whatever hangs on it.
#[test]
fn the_load_hangs_where_the_hoist_has_it() {
    let mut lab = Lab::new();
    let _ = lab.act(Act::Bench(3));
    lab.build();
    while !matches!(lab.rig, Rig::Hoist(_)) {
        let _ = lab.act(Act::NextStation);
        lab.build();
    }
    let _ = lab.act(Act::LoadUp);
    let height = |lab: &Lab| {
        let load = works(lab, 1.0).into_iter().find(|b| b.paint == LOAD).unwrap();
        load.at.position.y - load.shape.local_half_extents().y
    };
    let floor = height(&lab);
    for _ in 0..240 {
        lab.frame();
    }
    let Rig::Hoist(h) = &lab.rig else { unreachable!() };
    let up = h.reading().load.0;
    assert!(up > 0.2 && (height(&lab) - floor - HOIST * up).abs() < 1e-9, "{up}");
}
