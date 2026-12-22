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

/// The 40 t dozer, at 100 kPa on its tracks, sinks into wet clay up to its belly, which carries what they cannot, and it
/// drags itself on. It fell on past its belly before, stood on end in its rut and was thrown out of it.
#[test]
fn a_dozer_bogs_to_its_belly_in_mud_and_drives_on() {
    let mut c = Crawl::new(Machine::Dozer, Lie::Mud, Move::Straight).unwrap();
    run(&mut c, 5);
    let (r, belly) = (c.reading(), c.belly());
    println!("sunk {:.3} m, belly {:.1} kN, {:.3} m/s", r.sinkage, belly * 1e-3, r.speed);
    assert!((0.35..0.45).contains(&r.sinkage), "{r:?}");
    assert!(belly > 10e3, "{belly}");
    assert!((r.speed - 0.6).abs() < 0.03, "{r:?}");
}
