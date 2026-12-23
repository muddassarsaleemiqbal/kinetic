//! ENG-06 on a whole engine: what a fired, governed diesel does to its block and what its mounts pass on.

use super::*;

fn running(build: Build, heave: f64) -> MountedEngine {
    let mut e = MountedEngine::new(build, heave).unwrap();
    e.run(0.5);
    e.key();
    e.run(6.0);
    e
}

/// Cranked, it starts and settles at its idle, rocking hardest on the way there; keyed off, it stops.
#[test]
fn it_starts_shudders_and_settles_at_idle() {
    let mut e = MountedEngine::new(Build::FourBare, 9.0).unwrap();
    e.run(1.0);
    e.key();
    let mut rock = 0.0_f64;
    for _ in 0..4 {
        e.run(0.5);
        rock = rock.max(e.reading().rock);
    }
    e.run(6.0);
    let idle = e.reading();
    println!("rocked ±{:.2}° starting, ±{:.2}° at {:.0} rpm", rock.to_degrees(), idle.rock.to_degrees(), idle.rpm);
    assert!(!idle.cranking && (idle.rpm / IDLE - 1.0).abs() < 0.08, "{idle:?}");
    assert!(rock > 2.0 * idle.rock, "{} against {}", rock, idle.rock);
    e.key();
    e.run(8.0);
    assert!(e.reading().rpm.abs() < 5.0, "{:?}", e.reading());
}

/// Holding 300 N·m, put on it once it is up to speed (from its idle that much can stall it before its boost comes), the block leans back against its mounts by the torque over their stiffness in roll about their
/// centre, within 2 % (its weight, 0.2 m above them, tips it 0.8 % further), whatever its pulses.
#[test]
fn it_leans_by_the_torque_it_gives() {
    let mut e = running(Build::FourShafts, 9.0);
    e.throttle(true);
    e.run(2.0);
    e.set_load(300.0);
    e.run(10.0);
    let r = e.reading();
    let hand = -300.0 / e.roll_stiffness();
    println!("leans {:.3}°, hand {:.3}°; {:.0} rpm", r.mean_roll.to_degrees(), hand.to_degrees(), r.rpm);
    assert!((r.rpm / FAST - 1.0).abs() < 0.03, "{r:?}");
    assert!((r.mean_roll / hand - 1.0).abs() < 0.02, "{} against {hand}", r.mean_roll);
}

/// At 2,200 rpm an inline four without balance shafts shakes its mounts with `4 m r λ ω²`, and they pass the floor a
/// small part of it; its shafts leave less still, and stiff mounts pass more.
#[test]
fn soft_mounts_and_balance_shafts_keep_the_shaking_in() {
    let at = |build, heave| {
        let mut e = running(build, heave);
        e.throttle(true);
        e.run(6.0);
        e.reading()
    };
    let (bare, balanced, stiff) = (at(Build::FourBare, 9.0), at(Build::FourShafts, 9.0), at(Build::FourBare, 36.0));
    let omega = bare.rpm * PI / 30.0;
    let hand = 4.0 * 2.2 * 0.0615 * (0.0615 / 0.203) * omega * omega;
    println!(
        "shaking {:.0} N (hand {hand:.0} N): passed {:.0} N, {:.0} N on shafts, {:.0} N on stiff mounts",
        bare.shaking, bare.passed, balanced.passed, stiff.passed
    );
    assert!(bare.shaking > 0.6 * hand && bare.shaking < 1.05 * hand);
    assert!(bare.passed < 0.1 * hand && balanced.passed < bare.passed && stiff.passed > 4.0 * bare.passed);
}

/// Every build starts, idles and stays off its snubbers there.
#[test]
fn every_build_idles_on_its_mounts() {
    for build in Build::ALL {
        let e = running(build, 9.0);
        let r = e.reading();
        println!("{}: {:.0} rpm, rocks ±{:.3}°, passes ±{:.0} N", build.name(), r.rpm, r.rock.to_degrees(), r.passed);
        assert!((r.rpm / IDLE - 1.0).abs() < 0.1 && r.snubbed == 0, "{}: {r:?}", build.name());
    }
}

/// On mounts twelve years old, 1.8 times as stiff, it passes the floor more than half as much again at 2 200 rpm. With one torn it leans a third of a degree onto that corner's
/// snubber. Idling it beats on that at every shake, and more than ten times as much gets through; at 2 200 rpm it either goes on beating on it (eleven times and more) or
/// settles against it (nearly four), whichever its run up leaves it in.
#[test]
fn old_and_torn_mounts_let_its_shaking_out() {
    let at = |years: f64, torn: bool| {
        let mut e = MountedEngine::on(Build::FourBare, 9.0, Mounts { years, torn }).unwrap();
        e.run(0.5);
        e.key();
        e.run(6.0);
        let idling = e.reading().passed;
        e.throttle(true);
        e.run(6.0);
        println!("{years} years, torn {torn}: {:.3?}, {:.1} mm down", e.reading(), -1e3 * e.pose().position.y);
        (idling, e.reading())
    };
    let ((idles, new), (_, old), (beats, torn)) = (at(0.0, false), at(12.0, false), at(0.0, true));
    assert!(old.passed > 1.5 * new.passed && old.snubbed == 0);
    assert!(beats > 8.0 * idles, "{beats} of {idles} N at idle");
    assert!(torn.passed > 3.0 * new.passed && torn.mean_roll.abs() > 3e-3 && new.mean_roll.abs() < 1e-4);
}
