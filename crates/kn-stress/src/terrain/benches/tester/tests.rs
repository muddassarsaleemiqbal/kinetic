//! What the testers find, and that they keep.

use super::build::{Strip, grounds, over};
use super::{Dials, Setting};
use crate::terrain::Site;
use crate::terrain::benches::pick::Wetness;

/// The testers on one ground of a moist bench, set to `set`.
fn on(ground: &str, set: Setting) -> (Site, Dials) {
    let all: Vec<Strip> = grounds(Wetness::Moist).into_iter().filter(|g| g.0 == ground).collect();
    let (site, dials) = over(&all);
    dials.set(set);
    (site, dials)
}

/// What a tester's line reads, pass by pass: its sinkages, mm, its pulls and its efficiencies, %.
fn read(site: &Site, foot: &str) -> [Vec<f64>; 3] {
    let lines = site.describe();
    let line = lines.iter().find(|l| l.starts_with(foot)).expect("a tester");
    let numbers = |after: &str, end: &str| {
        let of = line.split(after).nth(1).and_then(|s| s.split(end).next()).unwrap_or_default();
        of.split(", ").filter_map(|n| n.trim().parse().ok()).collect()
    };
    [numbers("sinks ", " mm"), numbers("pulls ", " %"), numbers(" load at ", " %")]
}

fn run(site: &mut Site, seconds: u32) {
    for _ in 0..240 * seconds {
        let _ = site.step();
    }
}

/// In mud the first pass pays for the rut and the ones after it find it made: they sink little more, pull half as hard
/// again at least and lose less of their work (the multipass effect: Wong 2008, §4.5). Then both move over and start on
/// fresh ground. No soil is lost, and a run loaded from its save goes on as the first, bit for bit.
#[test]
fn a_second_pass_finds_its_rut_made() {
    let (mut site, dials) = on("clay mud", Setting::FIRST);
    run(&mut site, 21);
    let saved = site.save().expect("saves");
    let [sunk, pull, share] = read(&site, "a tyre");
    assert!(sunk[1] < 1.15 * sunk[0] && sunk[0] > 100.0, "{sunk:?}");
    assert!(pull[1] > 1.5 * pull[0] && share[1] > 1.4 * share[0], "{pull:?} {share:?}");
    assert!(share.iter().all(|e| *e < 90.0), "{share:?}");
    run(&mut site, 26);
    let fresh = |site: &Site, foot: &str| read(site, foot)[0].len() == 1;
    assert!(fresh(&site, "a tyre"), "{:?}", site.describe());
    let (mut again, _) = on("clay mud", Setting::FIRST);
    again.load(&saved).expect("loads");
    run(&mut again, 26);
    assert_eq!((again.hash(), dials.read()), (site.hash(), Setting::FIRST));
    run(&mut site, 8);
    assert!(fresh(&site, "tracks") && site.balanced(), "{:?}", site.describe());
}

/// Let down and unloaded, a tyre sinks less into soft ground and pulls more of its load: what a person finds with the
/// dials in a field after rain (Wong 2008, §2.5 and §4.2: a lower pressure on a longer patch).
#[test]
fn a_tyre_let_down_sinks_less_and_pulls_more() {
    let tried = |bar: f64| {
        let (mut site, _) = on("loam", Setting { bar, ..Setting::FIRST });
        run(&mut site, 9);
        let [sunk, pull, _] = read(&site, "a tyre");
        (sunk[0], pull[0])
    };
    let ((hard, less), (soft, more)) = (tried(2.4), tried(0.6));
    assert!(soft < 0.85 * hard && more > less + 5.0, "{hard} mm {less} %, let down {soft} mm {more} %");
}

/// A wheel that breaks through peat to its axle floats on it with less load and less air.
#[test]
fn a_tyre_floats_on_peat_once_unloaded_and_let_down() {
    let sunk = |set: Setting| {
        let (mut site, _) = on("peat", set);
        run(&mut site, 6);
        println!("{:?}", site.describe());
        read(&site, "a tyre")[0][0]
    };
    let (bogged, floats) = (sunk(Setting::FIRST), sunk(Setting { load: 15.0, bar: 0.4, ..Setting::FIRST }));
    assert!(bogged > 500.0 && floats < 250.0, "{bogged} mm, then {floats} mm");
}

/// A dial goes no further than its tyre stands, and each step can be taken back.
#[test]
fn the_dials_stop_at_their_ends() {
    let up = (0..40).fold(Setting::FIRST, |s, _| s.stepped([1.0; 3]));
    assert_eq!((up.load, up.bar, up.slip), (60.0, 2.4, 0.6));
    let down = (0..40).fold(Setting::FIRST, |s, _| s.stepped([-1.0; 3]));
    assert_eq!((down.load, down.bar, down.slip), (15.0, 0.4, -0.2));
    let there = Setting::FIRST.stepped([1.0, 1.0, 1.0]).stepped([-1.0, -1.0, -1.0]);
    assert!((there.slip - Setting::FIRST.slip).abs() < 1e-12 && there.load == Setting::FIRST.load);
}

/// Three seconds over dry loam hang dust in the air; over loam after rain none.
#[test]
fn dry_ground_raises_dust() {
    for (wet, some) in [(Wetness::Dry, true), (Wetness::Moist, false)] {
        let loam = grounds(wet).into_iter().filter(|g| g.0 == "loam").collect::<Vec<_>>();
        let (mut site, _) = over(&loam);
        run(&mut site, 3);
        let hangs = site.dust().map_or(0.0, |c| c.hangs().value());
        println!("{wet:?}: {:.3} g", 1e3 * hangs);
        assert_eq!(hangs > 0.0, some, "{wet:?}");
    }
}

/// Through 20 cm of snow a tyre and a crawler stand on the loam under it, and read so: a tyre's own sinkage starts again from the
/// layer that bears it, and it read 9 mm.
#[test]
fn what_breaks_through_the_snow_reads_the_snow_too() {
    let (mut site, _) = on("snow", Setting::FIRST);
    run(&mut site, 5);
    let [tyre, tracks] = ["a tyre", "tracks"].map(|foot| read(&site, foot)[0][0]);
    println!("tyre {tyre} mm, tracks {tracks} mm");
    assert!((200.0..350.0).contains(&tyre) && (200.0..tyre).contains(&tracks), "{tyre} mm, tracks {tracks} mm");
}
