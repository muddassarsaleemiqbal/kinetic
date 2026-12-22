//! LOD-18's parity and LOD-16's freight trains (`lod-systems.md` §6), at a tenth of its size.

use super::abroad;
use kn_lod_systems::StatWorld;

/// What each kind has burnt, kg, and run, m, and what all their batteries hold, C.
fn totals(w: &StatWorld, fresh: &StatWorld) -> [(f64, f64, f64); 5] {
    let mut out = [(0.0, 0.0, 0.0); 5];
    for (a, b) in w.agents().iter().zip(fresh.agents()) {
        let kind = &mut out[usize::try_from(a.archetype).unwrap()];
        kind.0 += b.fuel.value() - a.fuel.value();
        kind.1 += a.odometer.value();
        kind.2 += a.charge.value();
    }
    out
}

/// A thousand mixed vehicles, 890 on the road, ten freight trains, fifty ships and fifty aircraft, for twenty minutes
/// live on the master clock against the same skipped in 10 s steps: each kind's fuel, distance and charge agree within
/// LOD-18's 0.5 %, and nobody has run into the one ahead. A pickup, a train, a ship and an aircraft each burn what is
/// ordinary for them.
#[test]
fn lod_18_a_mixed_world_skipped_is_the_same_lived() {
    let fresh = abroad(10).unwrap();
    let mut live = fresh.clone();
    for now in 1..=1_200 * 240 {
        live.tick(now);
    }
    let mut skipped = fresh.clone();
    skipped.skip(120, 2_400);
    for (name, (l, s)) in ["pickup", "truck", "train", "ship", "aircraft"]
        .into_iter()
        .zip(totals(&live, &fresh).into_iter().zip(totals(&skipped, &fresh)))
    {
        println!(
            "{name}: {:.2} g/m, fuel {:+.3} %, distance {:+.3} %, charge {:+.3} %",
            1e3 * l.0 / l.1,
            100.0 * (s.0 / l.0 - 1.0),
            100.0 * (s.1 / l.1 - 1.0),
            100.0 * (s.2 / l.2 - 1.0)
        );
        for (a, b) in [(s.0, l.0), (s.1, l.1), (s.2, l.2)] {
            assert!((a / b - 1.0).abs() < 0.005, "{name}: {a} skipped, {b} live");
        }
    }
    println!("least room {:.1} m live, {:.1} m skipped", live.least_room().value(), skipped.least_room().value());
    assert!(live.least_room().value() > 2.0 && skipped.least_room().value() > 2.0, "someone ran into another");
}
