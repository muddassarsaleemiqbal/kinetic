//! The box changed well, without its clutch brake, on a hill and without its air.

use super::*;

/// Flat out from rest for `seconds`, on `hill`, set up by `ready`; prints it every 5 s.
fn away(hill: f64, seconds: u32, ready: fn(&mut Artic)) -> Artic {
    let mut t = Artic::new().unwrap();
    t.run(1.0);
    t.slope(hill);
    ready(&mut t);
    t.accelerate(1.0);
    for _ in 0..seconds / 5 {
        t.run(5.0);
        let r = t.reading();
        eprintln!(
            "{:3.0} s: {:4.1} km/h, gear {:2} {:?}, {:.0} rpm, {:.0} N·m, last change {:.2} s, clashes {}",
            r.time, r.road, r.gear, r.phase, r.engine.0, r.engine.1, r.change, r.clashes
        );
    }
    t
}

/// 40 t on 250 kW reach 80 km/h: `½ m v²` is 9.9 MJ, 40 s of all the engine has, and in practice some 60 to 100 s with
/// the drag and the changes. It gets there up through its gears, no dog offered at the wrong speed, each change under a second.
#[test]
fn it_goes_up_through_its_gears_without_a_clash() {
    let t = away(0.0, 90, |_| {});
    let r = t.reading();
    assert!(r.road > 75.0 && r.gear >= 11 && r.clashes == 0, "{r:?}");
    assert!((3..10).contains(&r.changes) && (0.2..1.0).contains(&r.change), "{r:?}");
}

/// With its clutch brake worn out the input has only its own drag to slow it, so each change up takes seconds, and the truck is
/// well behind after the same time.
#[test]
fn without_its_clutch_brake_it_waits() {
    let (well, worn) = (away(0.0, 30, |_| {}), away(0.0, 30, |t| assert!(!t.wear_brake())));
    let (a, b) = (well.reading(), worn.reading());
    assert!(b.change > 2.0 * a.change && b.road < a.road - 3.0 && b.clashes == 0, "{a:?} against {b:?}");
}

/// Up 6 % the hill takes 24.7 kN with the rolling, so 250 kW carry it at some 33 km/h; it settles there in a middle gear and does
/// not hunt. Its air gone there, the splitter and range stay as they are: on the flat again it has no higher than its third
/// main gear, and runs out of revolutions far short of 80.
#[test]
fn it_climbs_in_a_middle_gear_and_is_stuck_there_without_air() {
    let mut t = away(0.06, 60, |_| {});
    let r = t.reading();
    assert!((22.0..38.0).contains(&r.road) && (5..9).contains(&r.gear), "{r:?}");
    let before = r.changes;
    t.run(30.0);
    assert!(t.reading().changes <= before + 1, "it hunts: {:?}", t.reading());
    let range = place(t.reading().gear - 1).2;
    assert!(!t.bleed());
    t.slope(0.0);
    t.run(60.0);
    let r = t.reading();
    eprintln!("without air: {r:?}");
    assert_eq!(place(r.gear - 1).2, range);
}

/// Weeks on a spent dryer and a night at −15 °C leave 4 g of ice in the box's valves, where 2 g shut them: it pulls away and has its three main gears alone. Thawed
/// out, it has all twelve again.
#[test]
fn a_frosty_night_leaves_it_three_gears() {
    let run = |ready: fn(&mut Artic)| away(0.0, 60, ready).reading();
    let frozen = run(|t| assert!(t.freeze()));
    let thawed = run(|t| assert!(t.freeze() && !t.freeze()));
    eprintln!("frozen {frozen:?}\nthawed {thawed:?}");
    assert!(!frozen.air && (frozen.ice.value() - 4e-3).abs() < 1e-4 && frozen.road < 0.6 * thawed.road, "{frozen:?}");
    assert!(thawed.air && thawed.ice.value() < 1e-6 && thawed.gear > 9, "{thawed:?}");
}
