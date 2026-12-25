//! The bench's own handles: a valve slammed bursts the main, eased it does not, and the air vessel saves it.

use super::WaterMain;

/// Runs it `seconds`.
fn run(main: &mut WaterMain, seconds: f64) {
    let steps = (seconds / main.dt()).max(0.0);
    let mut gone = 0.0;
    while gone < steps {
        main.step();
        gone += 1.0;
    }
}

#[test]
fn slamming_the_valve_bursts_the_main_and_easing_it_does_not() {
    let Some(mut main) = WaterMain::new() else { panic!("no main") };
    run(&mut main, 0.5);
    main.slam();
    run(&mut main, 3.0);
    let r = main.reading();
    assert!(r.line.burst, "it stood {:.1} bar of {:.1}", 1e-5 * r.line.highest, 1e-5 * r.rating);
    let Some(mut main) = WaterMain::new() else { panic!("no main") };
    run(&mut main, 0.5);
    main.ease();
    run(&mut main, 8.0);
    assert!(!main.reading().line.burst, "eased, it still burst");
}

#[test]
fn the_air_vessel_holds_the_main_when_the_valve_is_slammed() {
    let Some(mut main) = WaterMain::new() else { panic!("no main") };
    main.air_vessel();
    assert!(main.reading().vessel);
    run(&mut main, 0.5);
    main.slam();
    run(&mut main, 3.0);
    let r = main.reading();
    assert!(!r.line.burst, "with the vessel it still burst at {:.1} bar", 1e-5 * r.line.highest);
    assert!(r.line.vessel < 0.05, "the vessel's gas was not squeezed: {:.4} m³", r.line.vessel);
}

/// Asked for time in pieces shorter than its own step, it goes on by all of it and no more.
#[test]
fn it_keeps_the_time_it_is_asked_for() {
    let Some(mut pieces) = WaterMain::new() else { panic!("no main") };
    let Some(mut steps) = WaterMain::new() else { panic!("no main") };
    pieces.ease();
    steps.ease();
    let (piece, count) = (1.0 / 240.0, 360_u32);
    for _ in 0..count {
        pieces.run(piece);
    }
    let short = steps.dt();
    run(&mut steps, piece * f64::from(count) - short);
    let [a, b] = [&pieces, &steps].map(|m| m.reading().line);
    assert!((0.45..0.55).contains(&a.open), "half its three seconds on, its valve stands {:.2} open", a.open);
    assert!((a.open - b.open).abs() < 0.01, "{} {}", a.open, b.open);
}
