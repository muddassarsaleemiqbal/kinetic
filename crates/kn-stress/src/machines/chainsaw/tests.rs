//! The saw against what a 50 cm³ saw does: its chain stands still at idle, a 250 mm cut takes the seconds it takes,
//! the brake stops the chain inside what EN ISO 11681-1 asks, and a clutch ridden in a pinched cut burns.

use super::Chainsaw;

/// The steps a second.
const RATE: u32 = 240;

/// Steps it `steps` steps, and gives the last reading.
fn run(saw: &mut Chainsaw, steps: u32) -> super::SawReading {
    for _ in 0..steps {
        saw.step();
    }
    saw.reading()
}

/// How long `steps` steps are, s.
fn seconds(steps: u32) -> f64 {
    f64::from(steps) / f64::from(RATE)
}

#[test]
fn its_chain_stands_still_at_idle_and_runs_when_the_throttle_is_opened() {
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    let idle = run(&mut saw, 240);
    assert!(idle.engine.0 > 2_000.0 && idle.engine.0 < 3_600.0, "idles at {:.0} rev/min", idle.engine.0);
    assert!(idle.chain < 0.5, "its chain creeps at {:.2} m/s", idle.chain);
    saw.throttle(1.0);
    let open = run(&mut saw, 480);
    assert!(open.engine.0 > 7_000.0, "opens to {:.0} rev/min", open.engine.0);
    assert!(open.chain > 7.0, "its chain runs at {:.1} m/s", open.chain);
    assert!(!open.clutch.0, "its clutch is still slipping at {:.1} m/s", open.chain);
}

#[test]
fn a_250_mm_cut_takes_about_six_seconds_leaning_with_a_mans_weight_on_the_bar() {
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.throttle(1.0);
    run(&mut saw, 360);
    saw.cut(0.25, 150.0);
    let mut through = None;
    for n in 0..20 * RATE {
        saw.step();
        if saw.reading().through {
            through = Some(seconds(n));
            break;
        }
    }
    let Some(t) = through else { panic!("it never cut through: {:?}", saw.reading()) };
    assert!((4.0..9.0).contains(&t), "it took {t:.1} s");
}

#[test]
fn the_chain_brake_stops_the_chain_inside_the_tenth_of_a_second_the_standard_asks() {
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.throttle(1.0);
    let open = run(&mut saw, 480);
    assert!(open.chain > 7.0);
    saw.brake(true);
    let mut stopped = None;
    for n in 0..RATE {
        saw.step();
        if saw.reading().chain < 0.1 {
            stopped = Some(seconds(n));
            break;
        }
    }
    let Some(t) = stopped else { panic!("the chain ran on: {:?}", saw.reading()) };
    assert!(t <= 0.12, "it took {t:.3} s to stop");
}

#[test]
fn riding_the_clutch_in_a_pinched_cut_burns_its_lining() {
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.throttle(1.0);
    run(&mut saw, 240);
    saw.pinch();
    let held = run(&mut saw, 4800);
    assert!(held.clutch.0, "the clutch is not slipping");
    assert!(held.clutch.2 > 250.0, "its lining reached {:.0} °C", held.clutch.2);
    assert!(saw.clutch().is_some_and(|c| c.left() < 1.0), "its lining is unharmed");
}

#[test]
fn the_nose_on_the_upper_quarter_throws_the_bar_up_and_the_brake_is_what_catches_it() {
    // Nothing catches it: the bar comes round fast.
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.throttle(1.0);
    run(&mut saw, 480);
    saw.kickback();
    let thrown = run(&mut saw, 60);
    assert!(thrown.kick.0 > 45.0, "the bar came up {:.0} degrees in a quarter of a second", thrown.kick.0);
    // The same kick with the brake thrown an inertia brake's 0.05 s in.
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.throttle(1.0);
    run(&mut saw, 480);
    saw.kickback();
    run(&mut saw, 12);
    saw.brake(true);
    let caught = run(&mut saw, 120);
    assert!(caught.chain < 0.1, "its chain still runs at {:.2} m/s", caught.chain);
    assert!(caught.kick.0 < 0.8 * thrown.kick.0, "braked, the bar still came up {:.0} degrees", caught.kick.0);
    assert!(caught.kick.1 < 10.0, "braked, it is still coming up at {:.0} degrees a second", caught.kick.1);
}

#[test]
fn a_crank_seal_that_has_gone_races_the_saw_at_idle_until_its_chain_creeps() {
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    let sound = run(&mut saw, 2 * RATE);
    assert!(sound.chain < 0.5, "a sound saw's chain runs at idle: {:.2} m/s", sound.chain);
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.age_seal();
    let gone = run(&mut saw, 4 * RATE);
    assert!(gone.seal.0, "the seal is not passing: {:?}", gone.seal);
    assert!(
        gone.engine.0 > sound.engine.0 + 600.0,
        "it idles at {:.0} rev/min against {:.0}",
        gone.engine.0,
        sound.engine.0
    );
    assert!(gone.chain > 1.0, "its chain stands still at {:.2} m/s", gone.chain);
}

#[test]
fn a_saw_worked_on_a_gone_seal_runs_lean_and_seizes_its_piston() {
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.throttle(1.0);
    saw.cut(0.25, 150.0);
    let sound = run(&mut saw, 120 * RATE);
    assert!(!sound.seized && sound.piston < 280.0, "a sound saw ran at {:.0} °C", sound.piston);
    let Some(mut saw) = Chainsaw::new() else { panic!("no saw") };
    saw.age_seal();
    saw.throttle(1.0);
    saw.cut(2.0, 150.0);
    let mut hottest: f64 = 0.0;
    let mut gone = saw.reading();
    for _ in 0..120 {
        gone = run(&mut saw, RATE);
        hottest = hottest.max(gone.piston);
        if gone.seized {
            break;
        }
    }
    assert!(hottest > 290.0, "lean, it only reached {hottest:.0} °C");
    assert!(gone.seized, "it has not seized: {gone:?}");
    assert!(run(&mut saw, 2 * RATE).chain < 0.5, "its chain still runs after it seized");
    saw.mend();
    let mended = run(&mut saw, 10 * RATE);
    assert!(!mended.seized, "a new seal and piston did not mend it");
}
