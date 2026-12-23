//! The telehandler against its weights' own moments.

use super::*;

fn out(levers: Levers, seconds: f64, machine: &mut Telehandler) -> Shown {
    machine.run(levers, seconds);
    let shown = machine.shown();
    println!("{shown:.2?}");
    shown
}

const LONGER: Levers = Levers { boom: 0.0, reach: 1.0, tilt: 0.0, feet: 0.0, sway: 0.0, go: 0.0 };
const UP: Levers = Levers { boom: 1.0, reach: 0.0, tilt: 0.0, feet: 0.0, sway: 0.0, go: 0.0 };

/// With 2 t on its forks it reaches out until its rear axle is light and stops there, short of where its weights' moments say it goes over; its limiter switched off it goes over
/// at about that reach. With its feet down it reaches farther.
#[test]
fn its_limiter_stops_it_short_of_tipping() {
    let site = Site { load: 2_000.0, slope: 0.0 };
    let tips = (0..90).map(|n| 0.1 * f64::from(n)).find(|&o| tips_at(o, false) < site.load).unwrap();
    let mut machine = Telehandler::new(site).unwrap();
    for _ in 0..12 {
        out(LONGER, 1.0, &mut machine);
    }
    let held = out(LONGER, 18.0, &mut machine);
    assert!(
        held.rear.1 && held.on && !held.over && held.boom[1] < tips && held.boom[1] > 0.5 * tips,
        "{held:?} {tips}"
    );
    machine.bypassed = true;
    let mut went = f64::INFINITY;
    for _ in 0..60 * 30 {
        machine.run(LONGER, 1.0 / 60.0);
        let shown = machine.shown();
        // Its rear axle weighs 9 kN itself: hanging from the frame it is off the ground.
        if shown.rear.0 < -8.8 {
            went = shown.boom[1];
            break;
        }
    }
    println!("tips at {tips}, went at {went}");
    assert!((went / tips - 1.0).abs() < 0.12);
    let mut stands = Telehandler::new(site).unwrap();
    out(Levers { feet: 1.0, ..Levers::default() }, 6.0, &mut stands);
    let farther = out(LONGER, 30.0, &mut stands);
    assert!(farther.boom[1] > held.boom[1] + 0.5);
}

/// The boom goes up 60° and its forks stay level within a degree; with the slave cylinder's hose burst they go up with it. The third section comes out as far as the second.
#[test]
fn its_forks_stay_level_and_its_third_section_follows() {
    let mut machine = Telehandler::new(Site::default()).unwrap();
    let high = out(UP, 11.0, &mut machine);
    assert!(high.boom[0] > 45.0 && high.tilt.abs() < 1.0 && high.on, "{high:?}");
    let far = out(LONGER, 10.0, &mut machine);
    assert!((far.boom[1] - 2.0 * far.boom[2]).abs() < 0.02 && far.boom[1] > 3.0, "{far:?}");
    // Its chains carry the third section, the forks and the load up the slope of the boom.
    let hand = (360.0 + 90.0 + 250.0 + 113.0 + 2_000.0) * G * far.boom[0].to_radians().sin() / 1e3;
    machine.run(Levers::default(), 4.0);
    let still = machine.shown();
    assert!((still.chains.0 / hand - 1.0).abs() < 0.05, "{still:?} {hand}");
    machine.cut();
    let fell = out(Levers::default(), 3.0, &mut machine);
    assert!(fell.boom[2] < 0.1, "{fell:?}");
    let mut burst = Telehandler::new(Site { load: 0.0, slope: 0.0 }).unwrap();
    burst.burst = true;
    let tipped = out(UP, 6.0, &mut burst);
    assert!((tipped.tilt / tipped.boom[0] - 1.0).abs() < 0.1, "{tipped:?}");
}

/// Across a slope of 12° it goes over with 3 t high up; levelled first it stands.
#[test]
fn it_levels_itself_on_a_slope() {
    let site = Site { load: 3_000.0, slope: 12.0 };
    let lifts = |level: bool| {
        let mut machine = Telehandler::new(site).unwrap();
        if level {
            for _ in 0..60 * 12 {
                let leans = machine.shown().leans;
                let sway = if leans < -9.5 { 0.0 } else { 1.0 };
                machine.run(Levers { sway, ..Levers::default() }, 1.0 / 60.0);
            }
        }
        out(UP, 14.0, &mut machine);
        for _ in 0..15 {
            out(LONGER, 1.0, &mut machine);
        }
        println!("{:.3?}", machine.lies());
        out(LONGER, 10.0, &mut machine)
    };
    assert!(lifts(false).over);
    let level = lifts(true);
    assert!(!level.over && level.on && level.forks[0] > 8.0, "{level:?}");
}
