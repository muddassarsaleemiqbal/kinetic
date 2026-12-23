//! The crane lifted well, against its limiter, over its side with the key turned, and in the wind.

use super::*;

fn show(what: &str, c: &Lifter) -> LifterReading {
    let r = c.reading();
    eprintln!(
        "{what}: {:.1} s, boom {:.1}° {:.1} m, reach {:.2} m, feels {:.2} t of {:.2} ({:?}) = {:.2}, limiter {:?}, wind {:.1?}, swing {:.2} m, stands {:?}",
        r.time,
        r.boom.0,
        r.boom.1,
        r.boom.2,
        r.load.0,
        r.load.1,
        r.load.2,
        r.used,
        r.limiter,
        r.wind,
        r.swing,
        r.stands
    );
    r
}

/// Its hook goes as its drum turns, 1.2 rad/s of 0.366 m: 0.44 m/s down and up again, its rope running over the head's sheave.
#[test]
fn its_hook_goes_with_its_drum() {
    for (load, way) in [(Load::Block, -1.0), (Load::Magnet, 1.0)] {
        let mut c = Lifter::new(load).unwrap();
        c.hold(Levers { hoist: way, ..Levers::default() });
        c.run(2.0);
        let y = |c: &Lifter| c.world().pose(c.load).unwrap().position.y;
        let from = y(&c);
        c.run(2.0);
        let rate = 0.5 * (y(&c) - from);
        eprintln!("{load:?}: {rate:.3} m/s");
        assert!((rate / way - 0.439).abs() < 0.01);
    }
}

/// The head's sheave turns with its rope and takes 2 % of its pull (DIN 15020-1, rolling bearings): hoisting 12 t at an even speed the winch pulls 1/0.98
/// of what hangs, and lowering 0.98 of it.
#[test]
fn its_winch_pulls_more_up_than_down() {
    for (way, share) in [(1.0, 1.0 / 0.98), (-1.0, 0.98)] {
        let mut c = Lifter::new(Load::Block).unwrap();
        c.hold(Levers { hoist: way, ..Levers::default() });
        c.run(3.0);
        let (mut winch, mut hangs) = (0.0, 0.0);
        for _ in 0..480 {
            c.step();
            let (w, h) = c.reading().rope;
            (winch, hangs) = (winch + w, hangs + h);
        }
        eprintln!("{way}: {:.2} kN on the winch's side, {:.2} on the load's", winch / 480.0, hangs / 480.0);
        assert!((winch / hangs / share - 1.0).abs() < 2e-3 && (hangs / 480.0 / 117.7 - 1.0).abs() < 0.02);
    }
}

/// Its load hanging still, the rams tell its limiter the 12 t to a few per cent. Slewed over its side and let down, the limiter stops the boom at its rated load with every pad on the ground,
/// and lets it back up.
#[test]
fn its_limiter_stops_it_short_of_tipping() {
    let mut c = Lifter::new(Load::Block).unwrap();
    c.run(6.0);
    let r = show("hung", &c);
    assert!((r.load.0 / 12.0 - 1.0).abs() < 0.05 && r.stands.0 == 0, "{r:?}");
    c.hold(Levers { slew: 1.0, ..Levers::default() });
    c.run(core::f64::consts::FRAC_PI_2 / 0.10);
    show("over the side", &c);
    c.hold(Levers { telescope: 1.0, hoist: -0.4, ..Levers::default() });
    c.run(30.0);
    show("out", &c);
    c.hold(Levers { luff: -1.0, hoist: 0.6, ..Levers::default() });
    c.run(40.0);
    let r = show("down", &c);
    assert!(r.limiter.0 && r.stands.0 == 0 && r.boom.0 > 5.0, "{r:?}");
    c.hold(Levers { luff: 1.0, ..Levers::default() });
    c.run(10.0);
    let r = show("back up", &c);
    assert!(!r.limiter.0 && r.used < 0.95, "{r:?}");
}

/// With the limiter's key turned the same boom goes on down over the same side: past the load that tips it the two pads behind leave the ground, and it goes on over
/// until its load and its boom lie on the ground and hold it.
#[test]
fn with_its_key_turned_it_goes_over() {
    let mut c = Lifter::new(Load::Block).unwrap();
    c.run(1.0);
    assert!(c.turn_key());
    c.hold(Levers { slew: 1.0, ..Levers::default() });
    c.run(core::f64::consts::FRAC_PI_2 / 0.10);
    c.hold(Levers { telescope: 1.0, hoist: -0.4, ..Levers::default() });
    c.run(30.0);
    c.hold(Levers { luff: -1.0, hoist: 0.6, ..Levers::default() });
    let (mut most, mut used) = ((0, 0.0_f64), 0.0);
    for _ in 0..60 {
        c.run(1.0);
        let r = c.reading();
        if r.stands.0 >= 2 && used <= 0.0 {
            used = r.used;
            show("two pads up", &c);
        }
        most = (most.0.max(r.stands.0), most.1.max(r.stands.1));
    }
    show("in the end", &c);
    eprintln!("leaned {:.1}° with {} pads up, from {used:.2} of its rated load", most.1, most.0);
    // The rated load is 0.85 of the one that tips it.
    assert!(most.0 >= 2 && most.1 > 10.0 && (1.05..1.45).contains(&used));
}

/// A wall panel of 8 t may be lifted in half the wind that 12 t of steel may, `9.8 √(9.6 / 39.2)` = 4.85 m/s; in 12 m/s it stands off by 3.4 kN over 78 and swings, and
/// the steel hangs still.
#[test]
fn a_wall_panel_is_a_sail() {
    let blown = |load: Load| {
        let mut c = Lifter::new(load).unwrap();
        c.run(1.0);
        c.blow(12.0);
        let mut most = 0.0_f64;
        for _ in 0..40 {
            c.run(0.25);
            most = most.max(c.reading().swing);
        }
        (most, c.reading().wind.1)
    };
    let (wall, steel) = (blown(Load::Wall), blown(Load::Block));
    eprintln!(
        "the panel swings {:.2} m and may be lifted in {:.2} m/s, the steel {:.3} m and {:.2}",
        wall.0, wall.1, steel.0, steel.1
    );
    assert!((wall.1 - 4.85).abs() < 0.01 && (steel.1 - 9.8).abs() < 1e-9);
    assert!(wall.0 > 0.25 && steel.0 < 0.05);
}

/// Its magnet let down on three 25 mm plates of 785 kg each, 7.7 kN: off, it leaves them. On, the first two come up with it and the third stays: a quarter of its face sends
/// some 38 mWb down, each plate carries 14.9 of that, so what crosses to the second is 23 mWb and pulls it with 4 × 13 kN, and what crosses to the third 8 mWb, 4 × 1.6 = 6.6 kN. With
/// the current gone the lower falls first and the upper after it.
#[test]
fn its_magnet_lifts_two_of_three_plates_and_drops_them_from_the_bottom() {
    let mut c = Lifter::new(Load::Magnet).unwrap();
    c.run(1.0);
    let under = |c: &Lifter| c.world().pose(c.load).unwrap().position.y - 0.5 * SIZE.y;
    let plates = |c: &Lifter| -> Vec<f64> {
        c.magnet.as_ref().unwrap().plates.iter().map(|&b| c.world().pose(b).unwrap().position.y).collect()
    };
    // Let down as a driver would, slower near the ground, until it lies on them; a jerk on a slack rope sheds the lower plates.
    let let_down = |c: &mut Lifter| {
        for _ in 0..9_600 {
            let over = under(c) - 0.076;
            if over < 0.0 {
                break;
            }
            c.hold(Levers { hoist: -(0.1 + 2.0 * over).min(1.0), ..Levers::default() });
            c.step();
        }
        c.hold(Levers::default());
        c.run(2.0);
    };
    let lift = |c: &mut Lifter, seconds: f64| {
        c.hold(Levers { hoist: 0.15, ..Levers::default() });
        c.run(seconds);
        c.hold(Levers::default());
        c.run(4.0);
    };
    let_down(&mut c);
    lift(&mut c, 8.0);
    eprintln!("off: {:.2} m, {:.3?}, {:?}", under(&c), plates(&c), c.magnet());
    assert_eq!(c.magnet().unwrap().lifted, 0);
    let_down(&mut c);
    assert!(c.switch());
    c.run(4.0);
    eprintln!("on: {:.3} m, {:.3?}, {:.1?}", under(&c), plates(&c), c.magnet());
    lift(&mut c, 12.0);
    let r = show("lifted", &c);
    eprintln!("{:.2} m, {:.3?}, {:.1?}", under(&c), plates(&c), c.magnet());
    assert!(c.magnet().unwrap().lifted == 2 && r.stands.0 == 0);
    assert!((r.load.0 - (1.35 + 2.0 * 0.785)).abs() < 0.3);
    let held = plates(&c);
    c.switch();
    let mut fell = [0.0_f64; 2];
    for n in 0..1_200_u32 {
        c.step();
        for ((f, now), was) in fell.iter_mut().zip(plates(&c).into_iter().skip(1)).zip(held.iter().skip(1)) {
            if *f == 0.0 && now < was - 0.1 {
                *f = f64::from(n) * DT;
            }
        }
    }
    eprintln!("fell after {fell:.2?} s, {:.1?}", c.magnet());
    assert!(fell[0] > 0.1 && fell[0] < fell[1] && fell[1] < 4.0);
}

/// A pipe choked at its middle hangs level and stays in its sling; the same pipe choked 1.2 m off its middle hangs
/// nose down, creeps through the choke and comes out of it, and the sling is worth three quarters of its rating
/// either way.
#[test]
fn a_pipe_choked_off_its_middle_runs_out_of_the_sling() {
    let mut level = Lifter::new(Load::Pipe).unwrap();
    level.run(10.0);
    let r = show("choked at the middle", &level);
    assert!((r.choker - 7.5).abs() < 0.05, "its choked sling is worth {:.2} t", r.choker);
    assert!(!r.choke.1 && !r.choke.2, "it is creeping: {:?}", r.choke);
    let tilt = |c: &Lifter| {
        let pose = c.world().pose(c.load).unwrap();
        (pose.rotation * kn_math::DVec3::X).y.abs().to_degrees()
    };
    assert!(tilt(&level) < 10.0, "it hangs {:.0} degrees off level", tilt(&level));
    let mut off = Lifter::new(Load::PipeOff).unwrap();
    off.run(1.0);
    let early = off.reading();
    assert!(early.choke.1, "the choke is not giving: {:?}", early.choke);
    assert!(tilt(&off) > tilt(&level), "it hangs as level as the one choked at its middle");
    off.run(20.0);
    let late = show("choked 1.2 m off", &off);
    assert!(late.choke.2, "the sling is still on it at {:.2} m", late.choke.0);
    assert!((late.choke.0 - 3.0).abs() < 0.1, "the choke stopped at {:.2} m", late.choke.0);
}

/// A new slewing ring turns the house as soon as the lever is pushed; a ring worn out leaves the pinion to cross
/// the lash in its teeth first, so the house stands still for a moment and then starts.
#[test]
fn a_worn_slewing_ring_stands_still_through_its_lash() {
    let starts = |worn: f64| {
        let mut crane = Lifter::new(Load::Block).unwrap_or_else(|| panic!("no crane"));
        crane.wear_ring(worn);
        crane.run(2.0);
        let house = |c: &Lifter| c.world().pose(c.house).map_or(DQuat::IDENTITY, |p| p.rotation);
        let from = house(&crane);
        crane.hold(Levers { slew: 1.0, ..Levers::default() });
        let mut waited = 0.0;
        while waited < 1.5 && from.angle_between(house(&crane)).to_degrees() < 0.05 {
            crane.run(0.02);
            waited += 0.02;
        }
        (waited, crane.reading())
    };
    let (soon, new) = starts(0.0);
    assert!((new.ring.0 - 0.3).abs() < 0.01 && !new.ring.3, "a new ring reads {:.2} mm of play", new.ring.0);
    let (late, old) = starts(30_000.0);
    assert!(old.ring.3 && old.ring.0 > 1.5, "a worn ring reads only {:.2} mm of play", old.ring.0);
    assert!(old.ring.1 > 0.2, "its lash is only {:.2} degrees", old.ring.1);
    assert!(soon < 0.2, "a new ring took {soon:.2} s to start the house");
    assert!(late > soon + 0.15, "worn, the house still started after {late:.2} s against {soon:.2}");
}
