//! TR-03 and TR-05 (`tracks.md` §8) on the terrain.

use kn_couple_traction::End;

use super::{Crawl, Lie, Machine, Move};

fn run(c: &mut Crawl, seconds: u32) {
    for _ in 0..240 * seconds {
        c.step();
    }
}

/// TR-03 on the terrain's loam: a machine turning on its spot feels no more than the closed form's `μ_t W L / 4` a track
/// at the friction of its ends' shoes, and no less than 0.85 of it, since the shoes by its middle have sheared less;
/// and it turns there, at its operator's 0.25 rad/s, its tracks on.
#[test]
fn tr03_a_pivot_on_loam_meets_the_closed_form() {
    for machine in [Machine::Excavator, Machine::Dozer] {
        let mut c = Crawl::new(machine, Lie::Loam, Move::Pivot).unwrap();
        run(&mut c, 6);
        let r = c.reading();
        println!("{machine:?}: moment {:.1} kN·m, closed form {:.1}", r.moment * 1e-3, r.formula * 1e-3);
        assert!((0.85..=1.0).contains(&(r.moment / r.formula)), "{r:?}");
        assert!((r.yaw - 0.25).abs() < 0.01, "{r:?}");
        assert!(c.at().x.hypot(c.at().z) < 0.2, "{:?}", c.at());
        assert!(r.sides.iter().all(|s| s.off.is_none()), "{r:?}");
    }
}

/// Along a 25° clay hillside both machines drive level at what their operator asks: the hill's pull across them is the
/// shoes' to hold, and they pay to compact only the ground they sink into, not the hill above them.
#[test]
fn a_crawler_drives_along_a_hillside() {
    for machine in [Machine::Excavator, Machine::Dozer] {
        let mut c = Crawl::new(machine, Lie::Slope, Move::Straight).unwrap();
        run(&mut c, 3);
        let from = c.at();
        run(&mut c, 3);
        let went = c.at() - from;
        println!("{machine:?}: {went:.3?}");
        assert!((went.x - 1.8).abs() < 0.02 && went.y.abs() < 0.02, "{went:?}");
    }
}

/// TR-05: the excavator turned down a 25° hillside keeps a track set to 45 mm of sag; bled to 130 mm, it throws the
/// outer one off its idler within the turn.
#[test]
fn tr05_a_slack_track_comes_off_in_a_turn_on_a_hillside() {
    let mut set = Crawl::new(Machine::Excavator, Lie::Slope, Move::Turn).unwrap();
    let mut slack = Crawl::new(Machine::Excavator, Lie::Slope, Move::Turn).unwrap();
    slack.leak();
    let mut off = None;
    for i in 0..240 * 14 {
        set.step();
        slack.step();
        if off.is_none() && slack.reading().sides[0].off.is_some() {
            println!("off at {:.2} s, {:.2?}, {:.3?}", f64::from(i) / 240.0, slack.at(), slack.reading().sides[0]);
            off = slack.reading().sides[0].off;
        }
    }
    println!("{:?}", set.reading());
    assert_eq!(off, Some(End::Idler));
    assert!(set.reading().sides.iter().all(|s| s.off.is_none()));
    assert!(slack.at().is_finite() && slack.reading().speed.abs() < 2.0, "{:?}", slack.reading());
}

/// The 40 t dozer, at 100 kPa on its tracks, sinks into wet clay up to its belly, which carries the last of its weight, and
/// wallows on at its operator's 0.6 m/s. Wong's clay (`n = 0.11`, `k = 1.84/b + 103`) would let its 0.61 m tracks down 0.41 m, and
/// its belly is 0.376 m up. Pressing that rut takes `2 b p z / (n + 1)`, 40 kN, and the clay holds its 3.9 m² of track with
/// 20.7 kPa and 6°, 117 kN at most: it pulls between the two, its belly dragging. It fell on past its belly once, stood on
/// end in its rut and was thrown out of it; and once the rounding of its ruts' memory had it read the clay as 0.2 m deeper
/// than it was, and stuck fast.
#[test]
fn a_dozer_sinks_to_its_belly_in_mud_and_wallows_on() {
    let mut c = Crawl::new(Machine::Dozer, Lie::Mud, Move::Straight).unwrap();
    run(&mut c, 5);
    let (r, belly) = (c.reading(), c.belly());
    let thrust: f64 = r.sides.iter().map(|s| s.thrust).sum();
    println!(
        "sunk {:.3} m, belly {:.1} kN, {:.3} m/s, thrust {:.1} kN",
        r.sinkage,
        belly * 1e-3,
        r.speed,
        thrust * 1e-3
    );
    assert!((0.37..0.41).contains(&r.sinkage), "{r:?}");
    assert!(belly > 10e3 && (40e3..117e3).contains(&thrust), "{belly}, {thrust}");
    assert!((r.speed - 0.6).abs() < 0.03, "{r:?}");
}

/// The rubber-belted tractor turns under way as it is asked on loam, its belts holding on their dry drums. In mud, a run
/// or two of the belt lays mud on them, and they pass `2 T₀ tanh(0.12 π / 2) = 16.8 kN` a side in the end: too little to
/// turn it, and they slip.
#[test]
fn a_belted_tractor_slips_on_muddy_drums() {
    let mut dry = Crawl::new(Machine::Tractor, Lie::Loam, Move::Turn).unwrap();
    let mut mud = Crawl::new(Machine::Tractor, Lie::Mud, Move::Turn).unwrap();
    let mut slipped = [0, 0];
    for i in 0..240 * 24 {
        if i % 480 == 0 {
            eprintln!(
                "{} {slipped:?} {} {:?}",
                i / 240,
                mud.reading().yaw,
                mud.reading().sides.iter().map(|s| (s.thrust, s.tension, s.slips)).collect::<Vec<_>>()
            );
        }
        for (c, slipped) in [&mut dry, &mut mud].into_iter().zip(&mut slipped) {
            c.step();
            *slipped += u32::from(c.reading().sides.iter().any(|s| s.slips));
        }
    }
    let (d, m) = (dry.reading().clone(), mud.reading().clone());
    println!("dry {d:?}\nmud {m:?}\nslipped {slipped:?}");
    assert!(slipped[0] == 0 && slipped[1] > 240, "{slipped:?}");
    assert!((d.yaw - 0.15).abs() < 0.02 && m.yaw < 0.8 * d.yaw, "{} and {}", d.yaw, m.yaw);
}

/// With three quarters of its cords cut, its outer belt snaps as it turns the tractor on its spot, and drives no more
/// until there is a new one on.
#[test]
fn a_cut_belt_snaps_when_it_is_pulled() {
    let mut torn = Crawl::new(Machine::Tractor, Lie::Loam, Move::Pivot).unwrap();
    (0..3).for_each(|_| assert!(torn.cut()));
    run(&mut torn, 8);
    let t = torn.reading();
    println!("torn {t:?}");
    assert!(t.sides[1].snapped && !t.sides[0].snapped && t.yaw < 0.2 && t.speed.abs() < 1.0, "{t:?}");
    assert!(torn.refit());
    torn.step();
    assert!(!torn.reading().sides[1].snapped);
}

/// An excavator's outer track run 100 km on dry pins and on a front roller that has stuck: its chain is longer, its teeth hollowed and the roller flat, each by its law's hand figure at the
/// tension and the load it ran with, and it goes on at its operator's pace on that much more thrust on that side.
#[test]
fn a_neglected_track_drags() {
    let mut c = Crawl::new(Machine::Excavator, Lie::Loam, Move::Straight).unwrap();
    run(&mut c, 8);
    let before = c.reading().clone();
    assert!(before.sides[1].drag < 1.0);
    (0..4).for_each(|_| assert!(c.neglect(25.0)));
    run(&mut c, 4);
    let r = c.reading();
    let [longer, hook, flat] = r.sides[1].worn;
    let load: f64 = r.loads.iter().sum::<f64>() / 14.0;
    // `a = (3 r k N s / 2 w)^⅓`: the roller's radius is 90 mm at a pitch of 190, its rails 80 wide.
    let hand = 2.0 * f64::cbrt(1.5 * 0.09 * 1.2e-13 * load * 100e3 / 0.08);
    println!(
        "{longer:.4} longer, {hook:.5} m hooked, flat {flat:.4} m of {hand:.4}, {:?}\n{before:?}\n{r:?}",
        r.sides[1].drag
    );
    assert!((flat / hand - 1.0).abs() < 0.15 && longer > 1e-3 && hook > 1e-4);
    // Its roller's 0.35 of its load at its shaft's leverage, the dry joints' and the teeth's.
    let roller = 0.35 * load * 0.37 / 0.95;
    assert!(r.sides[1].drag > roller && r.sides[1].drag < 3.0 * roller, "{} of {roller}", r.sides[1].drag);
    let [left, right] = [0, 1].map(|k| r.sides[k].thrust - before.sides[k].thrust);
    assert!((r.speed / before.speed - 1.0).abs() < 0.05, "{left} {right}");
    assert!(c.refit());
    c.step();
    assert!(c.reading().sides[1].drag < 1.0);
    assert!(!Crawl::new(Machine::Tractor, Lie::Loam, Move::Straight).unwrap().neglect(1.0));
}
