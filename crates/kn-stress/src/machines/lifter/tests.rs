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
