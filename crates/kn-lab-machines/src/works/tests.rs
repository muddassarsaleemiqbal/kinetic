//! That every machine whose shaft turns shows it in its works, and that its works stay the same pieces while they move.

use super::*;
use crate::sim::Act;

/// Every station of benches 1 to 4: started and run half a second, its works before and after one more beat are the same pieces,
/// and where a dial turns, or a ram or a load goes, pieces of them have moved.
#[test]
fn what_turns_in_a_machine_turns_in_its_works() {
    let mut turning = 0;
    for (bench, stations) in [(1, 5), (2, 5), (3, 8), (4, 16)] {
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
    assert!(turning >= 19, "only {turning} stations turned");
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

/// Bench 4's backhoe shows what its belt drives: the belt itself, the fan it turns and the alternator's pulley. The
/// works move while it runs, and with the belt off the belt is gone from them.
#[test]
fn the_backhoes_belt_shows_what_it_drives() {
    let mut lab = Lab::new();
    let _ = lab.act(Act::Bench(4));
    lab.build();
    while !matches!(lab.rig, Rig::Backhoe(_)) {
        assert!(lab.act(Act::NextStation), "bench 4 has no backhoe");
        lab.build();
    }
    let _ = lab.act(Act::Start);
    for _ in 0..240 {
        lab.frame();
    }
    let before = works(&lab, 1e-3);
    lab.frame();
    let after = works(&lab, 1e-3);
    let moved = before.iter().zip(&after).filter(|(a, b)| a.at.position != b.at.position).count();
    assert!(moved > 0, "nothing moves on a running backhoe");
    let _ = lab.act(Act::Glow);
    assert!(lab.note.contains("fan belt has gone"), "{}", lab.note);
    for _ in 0..240 {
        lab.frame();
    }
    let off = works(&lab, 1e-3);
    assert!(off.len() < before.len(), "its belt is still drawn: {} pieces against {}", off.len(), before.len());
}

/// The searchlight shows its work: the turntable turns the mast and lamp round with it, the jack's rod tilts the lamp,
/// and the lamp is drawn pale while it glows. Its pieces stay the same from beat to beat.
#[test]
fn the_searchlight_turns_and_tilts_where_it_shows() {
    let mut lab = Lab::new();
    let _ = lab.act(Act::Bench(2));
    lab.build();
    while !matches!(lab.rig, Rig::Searchlight(_)) {
        assert!(lab.act(Act::NextStation), "bench 2 has no searchlight");
        lab.build();
    }
    let still = works(&lab, 1e-3);
    assert!(!still.is_empty(), "the searchlight draws nothing");
    lab.act(Act::LoadUp);
    lab.act(Act::ShiftUp);
    for _ in 0..240 {
        lab.frame();
    }
    let before = works(&lab, 1e-3);
    lab.frame();
    let after = works(&lab, 1e-3);
    let same = before.iter().zip(&after).all(|(a, b)| a.shape == b.shape && a.paint == b.paint);
    assert!(before.len() == after.len() && same, "its pieces change from beat to beat");
    let moved = before.iter().zip(&after).filter(|(a, b)| a.at.position != b.at.position).count();
    assert!(moved > 0, "nothing moves while its table turns");
    let Rig::Searchlight(s) = &lab.rig else { panic!("the station is the searchlight") };
    assert!(s.reading().lamp.1 > 0.1, "its lamp is dark: {:?}", s.reading().lamp);
    let lit = before.iter().any(|b| b.paint.rgb == [242, 232, 186]);
    assert!(lit, "its lamp is not drawn as glowing");
    // The rod went out, so the lamp sits where the jack has tilted it, not where it stood.
    assert!(s.reading().rod.0 > 10.0, "its jack has not gone out: {:?}", s.reading().rod);
    let tilted = still.iter().zip(&before).filter(|(a, b)| a.at.position != b.at.position).count();
    assert!(tilted > 0, "nothing moved as the jack went out");
}
