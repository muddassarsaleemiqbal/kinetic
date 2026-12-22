use super::*;

/// It at `kmh` for some seconds, by its motors from nearly there.
fn at_speed(kmh: f64, old: bool) -> Express {
    let mut e = Express::new();
    if old {
        e.restring();
    }
    e.run(2.0);
    e.ask(kmh);
    e.speed = kmh / 3.6 - 1.0;
    e.run(8.0);
    println!("{kmh} km/h: {:?}", e.reading());
    e
}

/// It pulls away by its motors: 100 km/h in under a minute, on some hundred amps and more.
#[test]
fn it_pulls_away_on_its_line() {
    let mut e = Express::new();
    e.run(1.0);
    assert!((60.0..90.0).contains(&e.reading().push.0));
    e.ask(300.0);
    e.run(50.0);
    let r = e.reading();
    println!("{r:?}");
    assert!((90.0..180.0).contains(&r.road.0) && r.power.0 > 150.0 && r.closed == (true, true) && r.lost.0 == 0);
}

/// Under its new line it runs at 270 km/h with its push swinging and no arc. An old slack line's own waves run at 348 km/h: there it bounces off and burns.
#[test]
fn an_old_line_makes_it_arc() {
    let (new, old) = (at_speed(270.0, false), at_speed(270.0, true));
    let (n, o) = (new.reading(), old.reading());
    assert!((new.under().1 - 440.0).abs() < 1.0 && (old.under().1 - 348.0).abs() < 1.0);
    assert!(n.lost.1 < 0.02 && n.push.2 - n.push.1 > 60.0, "{n:?}");
    assert!(o.lost.1 > 5.0 * n.lost.1.max(0.01) && o.push.2 - o.push.1 > 1.3 * (n.push.2 - n.push.1));
    assert!(22.0 - o.strips.0 > 1.3 * (22.0 - n.strips.0));
}

/// Its strips worn through, its pantograph drops, its breaker opens and it rolls on with no power. New strips and up again, it goes on.
#[test]
fn worn_strips_drop_it() {
    let mut e = at_speed(200.0, false);
    e.wear(Meters::new(0.022));
    e.run(4.0);
    let r = e.reading();
    println!("{r:?}");
    assert!(r.closed == (false, false) && r.strips.1 < 0.1 && r.power.0 < 1.0 && r.road.0 < 199.5);
    e.renew();
    assert!(!e.raise() && e.raise());
    e.run(8.0);
    let r = e.reading();
    println!("{r:?}");
    assert!(r.closed.1);
    e.close();
    e.run(1.0);
    assert!(e.reading().closed == (true, true) && e.reading().power.0 > 20.0);
}
