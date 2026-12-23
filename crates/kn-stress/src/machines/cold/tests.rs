//! The cold start's bench against ENG-02 and ST-02 through the coupling.

use super::*;

/// Runs a start for `seconds`; returns its last reading and when it started, s.
fn start(settings: ColdSettings, seconds: f64) -> (ColdReading, Option<f64>) {
    let mut bench = ColdStart::new(settings).unwrap();
    let mut started = None;
    while bench.reading().time < seconds - 0.5 * ColdStart::dt() {
        bench.step();
        if started.is_none() && bench.reading().phase == Phase::Running {
            started = Some(bench.reading().time);
        }
    }
    (bench.reading(), started)
}

/// ENG-02 at −18 °C through the coupling: two full 760 CCA batteries crank the cold-soaked 4.5 L through the starter
/// after 5 s of pre-glow; the batteries sag under the crank but hold above SAE J537's 7.2 V, the engine starts within
/// 2 s of cranking and holds its 800 rpm idle. The intake breathes the day's air, 255.15 K at 1.5 m. Warm (20 °C) it
/// starts in under a second with a smaller sag.
#[test]
fn eng02_two_full_batteries_start_the_cold_diesel_and_sag_under_the_crank() {
    let (r, started) = start(ColdSettings::default(), 20.0);
    println!(
        "−18 °C, two full: {:?} at {:.0} rpm; started at {started:?} s; least {:.2} V cranking; intake {:.2} K",
        r.phase, r.rpm, r.least_volts, r.intake
    );
    assert_eq!(r.phase, Phase::Running);
    assert!(started.is_some_and(|t| t < 7.0), "started at {started:?}");
    assert!((700.0..900.0).contains(&r.rpm), "idle {} rpm", r.rpm);
    assert!(r.least_volts > 7.2 && r.least_volts < 11.0, "least {} V", r.least_volts);
    assert!((r.intake - 255.15).abs() < 0.05, "intake {} K", r.intake);
    let warm = ColdSettings { celsius: 20.0, glow: false, pre_glow: 0.0, ..ColdSettings::default() };
    let (w, started) = start(warm, 5.0);
    println!("20 °C: {:?} at {:.0} rpm; started at {started:?} s; least {:.2} V", w.phase, w.rpm, w.least_volts);
    assert!(started.is_some_and(|t| t < 1.0) && w.least_volts > r.least_volts);
}

/// ST-02 through the coupling: one battery under half charged (at a half it is a near thing, ENG-07) at −18 °C sags below 7.2 V under the starter, which cannot
/// carry the cold oil past a compression; the crank is let go at its 15 s limit without a start.
#[test]
fn st02_a_half_charged_battery_sags_below_its_rating_and_cannot_start_it() {
    let weak = ColdSettings { charge: 0.45, batteries: 1, ..ColdSettings::default() };
    let (r, started) = start(weak, 22.0);
    println!("−18 °C, one at 0.45: {:?}; least {:.2} V, {} clicks", r.phase, r.least_volts, r.clicks);
    assert_eq!(r.phase, Phase::Failed);
    assert!(started.is_none() && r.least_volts < 7.2, "least {} V", r.least_volts);
}

/// How a crank of `seconds` went: the mean crank speed over it, rad/s; the least battery voltage; and when it started, s
/// from the key.
fn cranked(settings: ColdSettings, step: f64, seconds: f64) -> (f64, f64, Option<f64>) {
    let mut bench = ColdStart::at(settings, step).unwrap();
    let from = if settings.glow { settings.pre_glow } else { 0.0 };
    bench.run(from);
    let (theta, mut started) = (bench.theta, None);
    while bench.time < from + seconds - 0.5 * step {
        bench.step();
        if started.is_none() && bench.phase == Phase::Running {
            started = Some(bench.time - from);
        }
    }
    ((bench.theta - theta) / seconds, bench.reading().least_volts, started)
}

/// ENG-07: cold starts at 240 Hz against the same bench at 24 kHz. Two full batteries start it on its plugs at −18 °C and at
/// −5 °C. At −25 °C they only crank it, at 80 rpm, too slow to light on its plugs or without, as does one there, or one two
/// fifths charged at −18 °C (from a half to three fifths it is a near thing which goes by the step: whether the second
/// compression is got over). Whether it starts is the same each time; the battery's lowest is within 0.15 V, a start within
/// 10 % at −5 °C and 0.4 s at −18 °C, near the coldest it lights at, and the speed cranked at, where it does not start, within 3 %.
#[test]
fn eng07_a_cold_start_is_its_fine_reference() {
    let cold = ColdSettings { pre_glow: 2.0, ..ColdSettings::default() };
    for (settings, within) in [
        (cold, Some(0.4)),
        (ColdSettings { celsius: -5.0, ..cold }, Some(0.075)),
        (ColdSettings { celsius: -25.0, ..cold }, None),
        (ColdSettings { celsius: -25.0, glow: false, ..cold }, None),
        (ColdSettings { celsius: -25.0, glow: false, batteries: 1, ..cold }, None),
        (ColdSettings { charge: 0.4, batteries: 1, ..cold }, None),
    ] {
        let (a, b) = (cranked(settings, 1.0 / 240.0, 2.0), cranked(settings, 1.0 / 24_000.0, 2.0));
        let at = format!("{:.0} °C, {} at {:.1}", settings.celsius, settings.batteries, settings.charge);
        println!("{at}: {a:.3?} against {b:.3?}");
        assert!((a.1 - b.1).abs() < 0.15, "{at}: down to {} V against {}", a.1, b.1);
        match (a.2, b.2) {
            (Some(x), Some(y)) if within.is_some_and(|w| (x - y).abs() < w) => {}
            (None, None) if within.is_none() => {
                assert!((a.0 / b.0 - 1.0).abs() < 0.03, "{at}: {} rad/s against {}", a.0, b.0)
            }
            (x, y) => panic!("{at}: started at {x:?} s against {y:?}"),
        }
    }
}

/// The bench is deterministic: two runs read the same to the bit.
#[test]
fn the_cold_start_is_deterministic() {
    let (a, _) = start(ColdSettings::default(), 7.0);
    let (b, _) = start(ColdSettings::default(), 7.0);
    assert_eq!(a.rpm.to_bits(), b.rpm.to_bits());
    assert_eq!(a.volts.to_bits(), b.volts.to_bits());
}

/// An engine out of fuel at 0 °C. At 15 s, where a starter's maker says to let go, its armature is warm to the hand;
/// the key held round instead, it burns open in some three minutes and the engine stops, with charge still in the batteries.
#[test]
fn a_starter_cranked_without_a_rest_burns_out() {
    let day = ColdSettings { celsius: 0.0, glow: false, ..ColdSettings::default() };
    let mut bench = ColdStart::new(day).unwrap();
    bench.fuel(false);
    bench.hold();
    let (mut at_limit, mut burnt) = (0.0, None);
    for k in 0..(300 * 240) {
        bench.step();
        let r = bench.reading();
        if k == 15 * 240 {
            at_limit = r.starter_celsius;
        }
        if k % 1200 == 0 {
            eprintln!(
                "{:.0} s: {:.0} rpm {:.0} A {:.1} V, armature {:.0} °C, {:?}",
                r.time, r.rpm, r.starter_amps, r.volts, r.starter_celsius, r.phase
            );
        }
        if r.burnt {
            burnt.get_or_insert(r.time);
        }
    }
    let r = bench.reading();
    let burnt = burnt.expect("it never burnt out");
    eprintln!("{at_limit:.0} °C at 15 s, burnt at {burnt:.1} s");
    assert!((60.0..280.0).contains(&burnt) && r.rpm.abs() < 1.0 && r.starter_amps.abs() < 1.0);
    assert!((10.0..60.0).contains(&at_limit));
}

/// Its brushes worn to the last of their life float, and it cranks slower; past it nothing turns, nor does the solenoid click: its pull-in
/// winding finds its earth through the motor.
#[test]
fn a_starter_with_worn_brushes_does_not_turn() {
    let crank = |starts: f64| {
        let mut bench = ColdStart::new(ColdSettings { glow: false, celsius: 0.0, ..ColdSettings::default() }).unwrap();
        bench.wear_brushes(starts);
        bench.fuel(false);
        bench.run(1.0);
        (bench.theta, bench.reading().clicks, bench.reading().brushes)
    };
    let (new, floating, gone) = (crank(0.0), crank(38_500.0), crank(45_000.0));
    eprintln!("{new:?} {floating:?} {gone:?}");
    assert!(floating.0 < 0.95 * new.0 && gone.0 < 0.1 * new.0 && gone.1 == 0);
}

/// Two full batteries on a mild day, and an earth strap left to the salt: a winter or two on it still starts, slower; after
/// four, with 130 mΩ in the way, the starter has a few volts left, and the batteries hold up well while the strap, not
/// they, is what is wrong.
#[test]
fn a_rotten_earth_strap_leaves_the_starter_short_of_volts() {
    let mild = ColdSettings { celsius: 5.0, ..ColdSettings::default() };
    let mut last = 0.0;
    for (years, starts) in [(0.0, true), (1.0, true), (4.0, false)] {
        let (r, started) = start(ColdSettings { strap_years: years, ..mild }, 22.0);
        println!(
            "{years} winters, {:.2} mΩ: {started:?}, least {:.2} V, {} clicks",
            r.strap.0 * 1e3,
            r.least_volts,
            r.clicks
        );
        assert_eq!(started.is_some(), starts, "{years} winters");
        assert!(r.least_volts > last, "the batteries give less as the strap lets less through");
        last = r.least_volts;
    }
}

/// Jump leads on a battery a tenth charged at −5 °C, too flat to turn the diesel over fast enough: 25 mm² ones start it; 10 mm² ones lose half as much again on the way, turn it
/// slower. Crossed, a thousand amperes go round through both batteries and run the jackets off the leads; and at −30 °C, where the flat battery's
/// own resistance is the most of it, its supply is turned under its earth, its alternator's diodes conduct and the main fuse goes.
#[test]
fn jump_leads_start_it_thin_ones_struggle_and_crossed_ones_blow_its_fuse() {
    let settings = ColdSettings { celsius: -5.0, charge: 0.1, batteries: 1, ..ColdSettings::default() };
    let run = |help: Help, celsius: f64| {
        let mut bench = ColdStart::new(ColdSettings { celsius, ..settings }).unwrap();
        bench.jump(help);
        let (mut lost, mut turns) = (0.0_f64, 0.0_f64);
        for _ in 0..240 * 20 {
            bench.step();
            let r = bench.reading();
            if r.phase == Phase::Cranking {
                lost = lost.max(bench.jumping().unwrap().lost);
                turns = turns.max(r.rpm);
            }
        }
        println!("{help:?} lost {lost:.2} rpm {turns:.0} {:?} {:?}", bench.reading(), bench.jumping());
        (bench.reading(), bench.jumping().unwrap(), lost)
    };
    let alone = run(Help::None, -5.0);
    let stout = run(Help::Stout, -5.0);
    let thin = run(Help::Thin, -5.0);
    let crossed = run(Help::Crossed, -5.0);
    let cold = run(Help::Crossed, -30.0);
    assert!(alone.0.phase != Phase::Running && stout.0.phase == Phase::Running);
    assert!(stout.1.sparked && stout.1.lights == [false; 2]);
    assert!(thin.2 > 1.3 * stout.2 && !stout.1.blown && !thin.1.blown);
    assert!(crossed.1.ran && !crossed.1.blown && crossed.0.phase != Phase::Running);
    assert!(cold.1.blown && cold.1.diodes > 300.0 && cold.0.phase != Phase::Running);
}

/// A start module of supercapacitors on the same battery starts it too. At −20 °C a cold diesel wants more than the module has: it turns
/// it until it is down to a third. What it gave is what each cell's voltage fell by, `Q = C₀ ΔV + ½ k_V Δ(V²)`, the most on the one
/// that holds a tenth less than its fellows.
#[test]
fn a_module_of_supercapacitors_starts_it_until_it_is_empty() {
    let run = |help: Help, celsius: f64| {
        let settings = ColdSettings { celsius, charge: 0.1, batteries: 1, ..ColdSettings::default() };
        let mut bench = ColdStart::new(settings).unwrap();
        bench.jump(help);
        let (mut gave, mut turns, mut open) = (0.0, 0.0_f64, (0.0, 0.0));
        for _ in 0..240 * 20 {
            bench.step();
            let j = bench.jumping().unwrap();
            gave += j.amps / 240.0;
            open = j.cells;
            if bench.reading().phase == Phase::Cranking {
                turns = turns.max(bench.reading().rpm);
            }
        }
        println!(
            "{help:?} at {celsius}: gave {gave:.0} A s, {open:.3?} V left on its cells, {turns:.0} rpm, {:?}",
            bench.reading().phase
        );
        (bench.reading().phase == Phase::Running, gave, open)
    };
    for (celsius, wanted) in [(-5.0, true), (-20.0, false)] {
        let (starts, gave, open) = run(Help::Module, celsius);
        for (share, each) in [(0.90, open.0), (1.02, open.1)] {
            let hand = share * (2000.0 * (2.5 - each) + 200.0 * (2.5 * 2.5 - each * each));
            assert!((gave / hand - 1.0).abs() < 0.01, "{gave} A s against {hand}");
        }
        assert_eq!(starts, wanted);
    }
    assert!(!run(Help::None, -5.0).0);
}

/// With its time relay set to half a minute the plugs burn on after the starter lets go, take their 40 A from the batteries for as long, and go out by themselves; set to nothing they go
/// with the starter. Once it fires on every cylinder this engine no longer needs them: it leaves as much of its fuel unburnt with them as without.
#[test]
fn its_plugs_glow_on_after_it_runs() {
    let run = |after: f64| {
        let mut c = ColdStart::new(ColdSettings { after_glow: after, ..ColdSettings::default() }).unwrap();
        while c.reading().phase != Phase::Running {
            c.step();
        }
        let (from, unburnt) = (c.reading().time, c.engine.books.unburnt());
        let mut out = None;
        while c.reading().time < from + 40.0 {
            c.step();
            if !c.glows() && out.is_none() {
                out = Some(c.reading().time - from);
            }
        }
        (out.unwrap(), c.engine.books.unburnt() - unburnt)
    };
    let (none, half) = (run(0.0), run(30.0));
    println!("out after {:.3} and {:.3} s; unburnt {:.2e} and {:.2e} J", none.0, half.0, none.1, half.1);
    assert!(none.0 < 0.05 && (half.0 - 30.0).abs() < 0.05);
    assert!((half.1 / none.1 - 1.0).abs() < 0.05);
}
