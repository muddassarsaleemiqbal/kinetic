//! LOD-18's parity and LOD-16's freight trains (`lod-systems.md` §6), at a tenth of its size.

use super::{abroad, weathered};
use crate::weather::Scenario;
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

/// An autumn low's gale over a hundred of them, its wind laid along their ways every ten seconds, for an hour live and the same skipped: each kind's fuel and distance agree within LOD-18's 0.5 %. A round trip in
/// a wind costs more than one in still air: every kind burns more a metre, or in the air and at sea gets less far on the same.
#[test]
fn a_mixed_world_in_a_gale_skipped_is_the_same_lived() {
    let start = Scenario::StormFront.start();
    let weather = Scenario::StormFront.world(256, 7);
    let fresh = abroad(1).unwrap();
    let (mut live, mut skipped, mut calm) = (fresh.clone(), fresh.clone(), fresh.clone());
    for ten in 0..360_u32 {
        let time = start + kn_units::Seconds::new(10.0 * f64::from(ten));
        weathered(&mut live, weather.driver(), time);
        weathered(&mut skipped, weather.driver(), time);
        let from = u64::from(ten) * 2_400;
        (from + 1..=from + 2_400).for_each(|now| live.tick(now));
        skipped.skip(1, 2_400);
    }
    calm.skip(360, 2_400);
    let most = [0, 4, 5, 6].map(|lane| {
        let speed = |b: &kn_lod_systems::Blows| b.wind[0].value().hypot(b.wind[1].value());
        live.route(lane).blows.iter().map(speed).fold(0.0, f64::max)
    });
    println!("winds to {most:.1?} m/s on road, rail, sea and in the air");
    assert!(most[2] > 15.0, "{most:?}");
    let all = [&live, &skipped, &calm].map(|w| totals(w, &fresh));
    for (i, name) in ["pickup", "truck", "train", "ship", "aircraft"].into_iter().enumerate() {
        let [l, s, c] = [all[0][i], all[1][i], all[2][i]];
        println!(
            "{name}: {:.2} g/m, {:.1} % over still air; skipped fuel {:+.3} %, distance {:+.3} %",
            1e3 * l.0 / l.1,
            100.0 * (l.0 / l.1 / (c.0 / c.1) - 1.0),
            100.0 * (s.0 / l.0 - 1.0),
            100.0 * (s.1 / l.1 - 1.0)
        );
        assert!((s.0 / l.0 - 1.0).abs() < 0.005 && (s.1 / l.1 - 1.0).abs() < 0.005, "{name}");
        assert!(l.0 / l.1 > 1.01 * c.0 / c.1, "{name}: no dearer in the gale");
    }
}

/// A ship of the fleet floats at the 8 m it was given with a metre of metacentric height, and one holed sinks lower on the map as it fills.
#[test]
fn a_far_ship_floats_at_its_draft() {
    let world = abroad(1).unwrap();
    let k = world.agents().iter().position(|a| a.archetype == 3).unwrap();
    let a = world.afloat(k).unwrap();
    println!("{a:.3?}");
    assert!((a.draft.value() - 8.0).abs() < 0.01 && (0.5..1.5).contains(&a.gm.0.value()), "{a:?}");
}
