//! The four-wheel drive at work.

use super::{Case, Ground, Offroad};

/// It on `ground` rising at `slope`, two or four wheels driven, after `seconds` of a driver holding `speed`.
fn climbs(
    case: Case,
    ground: Ground,
    slope: f64,
    (four, locked): (bool, bool),
    (speed, seconds): (f64, f64),
) -> Offroad {
    let mut o = Offroad::new(case, ground, slope).unwrap();
    o.run(1.0);
    o.four(four);
    o.lock(locked);
    o.go(speed);
    o.run(seconds);
    println!("{case:?} {ground:?} {slope} four {four} locked {locked}: {:.2?}", o.reading());
    o
}

/// On packed snow its rear axle alone spins at the foot of a hill that all four wheels climb, by either case.
#[test]
fn all_four_climb_a_snowy_hill_that_two_cannot() {
    let two = climbs(Case::PartTime, Ground::Snow, 0.18, (false, false), (2.0, 20.0)).reading();
    let four = climbs(Case::PartTime, Ground::Snow, 0.18, (true, false), (2.0, 20.0)).reading();
    let full = climbs(Case::FullTime, Ground::Snow, 0.18, (false, false), (2.0, 20.0)).reading();
    assert!(two.going.1 < 12.0 && two.spins[2].max(two.spins[3]) > 1.0, "{two:?}");
    assert!(four.going.1 > 25.0 && four.going.0 > 6.0, "{four:?}");
    assert!(full.going.1 > 25.0, "{full:?}");
}

/// Round a tight turn on a dry road, locked, its two axles work against each other: the front one is driven by less than nothing or the
/// rear by more than the turn needs. On two wheels, and through the full-time case, they do not.
#[test]
fn it_winds_up_round_a_dry_turn() {
    let turn = |case: Case, four: bool| {
        let mut o = Offroad::new(case, Ground::Dry, 0.0).unwrap();
        o.run(1.0);
        o.four(four);
        o.steer(1.0);
        o.go(2.0);
        o.run(12.0);
        let (mut fights, mut torque) = (0.0, 0.0);
        for _ in 0..480 {
            o.step();
            let [rear, front] = o.reading().axles;
            fights += (rear - front) / 480.0;
            torque += o.reading().engine.1 / 480.0;
        }
        println!("{case:?} four {four}: rear less front {fights:.0} N·m, engine {torque:.1} N·m, {:.2?}", o.reading());
        (fights, torque)
    };
    let (two, light) = turn(Case::PartTime, false);
    let (four, heavy) = turn(Case::PartTime, true);
    let (full, easy) = turn(Case::FullTime, false);
    assert!(four > two + 400.0 && four > full + 400.0, "{two} {four} {full}");
    assert!(heavy > 1.3 * light && easy < 1.2 * light, "{light} {heavy} {easy}");
}

/// The planetary centre gives the rear axle its 60 % by its teeth, up a hill and round a turn alike, and does not wind up; locked, the shares are whatever the tyres make of them.
#[test]
fn a_planetary_centre_splits_by_its_teeth() {
    let share = |steer: f64, locked: bool| {
        let mut o = Offroad::new(Case::Uneven, Ground::Dry, if steer == 0.0 { 0.2 } else { 0.0 }).unwrap();
        o.run(1.0);
        o.four(locked);
        o.steer(steer);
        o.go(2.0);
        o.run(10.0);
        let [rear, front] = o.reading().axles;
        println!("steer {steer} locked {locked}: {rear:.0} and {front:.0} N·m, {:.2}", rear / (rear + front));
        [rear, front]
    };
    for steer in [0.0, 1.0] {
        let [rear, front] = share(steer, false);
        assert!((rear / (rear + front) - 0.6).abs() < 1e-3, "{rear} and {front} N·m");
    }
    // Wound up against each other they come to next to nothing between them, so it is each that is asked for.
    let [rear, front] = share(1.0, true);
    assert!(rear > 1_000.0 && front < -1_000.0, "{rear} and {front} N·m");
}

/// Over crossed humps two of its wheels hang, one at each end, and take all the torque there is; with its rear axle locked it goes on.
#[test]
fn a_locker_takes_it_over_crossed_humps() {
    let over = |locked: bool| {
        let mut o = Offroad::new(Case::PartTime, Ground::Humps, 0.10).unwrap();
        o.run(1.0);
        assert!(o.low(true));
        o.four(true);
        o.lock(locked);
        o.go(0.6);
        let mut least = f64::MAX;
        for k in 0..23 {
            o.run(1.0);
            least = o.reading().loads.into_iter().fold(least, f64::min);
            if k % 3 == 0 {
                println!("{:.2?}", o.reading());
            }
        }
        println!("locked {locked}, least load {least:.2} kN");
        o.reading()
    };
    let (open, locked) = (over(false), over(true));
    assert!(open.going.1 < locked.going.1 - 5.0 && open.spins.into_iter().fold(0.0, f64::max) > 0.5, "{open:?}");
    assert!(locked.going.1 > 17.0, "{locked:?}");
}

/// Up a slope of 54 % its first gear is not enough: in high range it hangs on its slipping clutch, or rolls back. In low range it creeps up.
#[test]
fn low_range_climbs_what_first_gear_cannot() {
    let creep = |low: bool| {
        let mut o = Offroad::new(Case::PartTime, Ground::Dry, 0.54).unwrap();
        o.run(1.0);
        assert!(o.low(low));
        o.four(true);
        o.go(0.6);
        o.run(20.0);
        println!("low {low}: {:.2?}", o.reading());
        o.reading()
    };
    let (high, low) = (creep(false), creep(true));
    assert_eq!((high.case, low.case), ((Some(false), true), (Some(true), true)));
    assert!(low.going.0 > 1.5 && low.going.1 > high.going.1 + 5.0 && !low.engine.2, "{low:?}");
    assert!(high.going.0 < 1.5, "{high:?} {low:?}");
}
