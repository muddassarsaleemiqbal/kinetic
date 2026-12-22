use super::*;

/// The rows' shares and the reserve add up to the whole frame, as §3.1's table does (8.00 ms, 0.05 of it kept back);
/// the worsts sum past the cap, which holds because no two fall in one frame.
#[test]
fn the_rows_shares_make_the_frame() {
    let (average, worst) = Row::ALL.iter().fold((0.0, 0.0), |(a, w), r| (a + r.share().0, w + r.share().1));
    assert!((average + 0.05 - WHOLE.0).abs() < 1e-9, "{average}");
    assert!((worst - 13.70).abs() < 1e-9, "{worst}");
    for (i, r) in Row::ALL.iter().enumerate() {
        let mut rows = Rows::default();
        rows.add(*r, 1.0);
        assert_eq!(Row::ALL.iter().position(|&q| rows.get(q) > 0.0), Some(i));
    }
}

/// Two seconds of the shared frame: every built system does its work in the one world (its row has time in it, and no
/// row of a system not built yet does), and nothing breaks for sharing it. The ten vehicles are where they were put
/// and moving, no person has fallen, no soil is lost, no network failed to solve, and the traffic stays statistical.
#[test]
fn every_system_works_in_one_world() {
    let (m, site) = measure(60, 60).unwrap();
    for row in Row::ALL {
        assert_eq!(m.average.get(row) > 0.0, row.built(), "{}: {}", row.name(), m.average.get(row));
    }
    assert!(m.balanced);
    assert_eq!(m.faults, (0, 0));
    let fresh = Shared::new().unwrap();
    let moved: Vec<f64> = site.vehicles().zip(fresh.vehicles()).map(|(a, b)| (a - b).length()).collect();
    assert_eq!(moved.len(), 10);
    assert!(site.vehicles().all(|p| p.is_finite() && p.y.abs() < 3.0), "{:?}", site.vehicles().collect::<Vec<_>>());
    // The pickups roll at 5 m/s and the field machines at 1 to 2; the excavator stands and digs.
    assert!(moved[..5].iter().all(|d| *d > 4.0), "{moved:?}");
    assert!(moved[5..9].iter().all(|d| *d > 1.0), "{moved:?}");
    let people = site.people();
    assert_eq!((people.full, people.falls), (7, 0), "{people:?}");
    let held = site.held();
    assert_eq!(held.vehicles.iter().sum::<usize>(), 10);
    assert_eq!(held.traffic, [0, 0, 0, 1_000, 0], "{held:?}");
    assert!(site.works().dug() > 0);
}

/// Saved a third of a second in and read back into a site never stepped, it goes on bit for bit.
#[test]
fn the_shared_frame_goes_on_bit_for_bit_from_a_save() {
    let r = round_trip(20, 10).unwrap().unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
    assert_ne!(r.saved, r.after[0]);
}

/// The same state on one thread and ten.
#[test]
fn the_shared_frame_is_the_same_on_one_thread_and_ten() {
    let [one, ten] = determinism(20);
    assert!(one.is_some());
    assert_eq!(one, ten);
}
