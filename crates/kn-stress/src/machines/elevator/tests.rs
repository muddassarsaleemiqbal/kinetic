use super::*;

fn show(e: &Elevator, what: &str) {
    println!("{what}: {:?} chain {:?} {:?}", e.reading(), e.chain().stretch(), e.chain().harm());
}

fn working() -> Elevator {
    let mut e = Elevator::new().expect("its motor's plate fits a circuit");
    e.switch();
    e.run(3.0);
    e.feed(50.0);
    e.run(30.0);
    e
}

/// It lifts what it is fed, 50 t/h by 22 m and the digging: 3.7 kW at its head and some 2 kN on its chain; and the motor has two thirds of its load.
#[test]
fn it_lifts_what_it_is_fed() {
    let e = working();
    show(&e, "at work");
    let r = e.reading();
    assert!((r.grain.0 / 50.0 - 1.0).abs() < 0.05 && r.settled);
    let lifts = 50.0 / 3.6 * G * (TALL + DIGS);
    let head = r.belt.0 * PI / 30.0 * r.chain.0 * 0.173;
    println!("{head:.0} W at its head, {lifts:.0} W of lifting");
    assert!((head / (lifts + DRAG * r.belt.1) - 1.0).abs() < 0.08);
    assert!(r.motor.0 > 1_455.0 && !r.stopped && e.chain().harm() == (0, false));
}

/// A stick in the boot: the belt stands while its pulley rubs on it with ten kilowatts, and the motion switch stops the motor at once. Bridged, the pulley rubs on
/// until the motor's overload relay trips.
#[test]
fn a_jam_makes_the_belt_slip_until_something_stops_the_motor() {
    let mut e = working();
    e.jam();
    e.run(1.5);
    show(&e, "jammed, motion switch");
    assert!(e.reading().stopped && !e.on());
    let mut e = working();
    e.bridge();
    e.jam();
    e.run(2.0);
    show(&e, "jammed, switch bridged");
    let r = e.reading();
    assert!(r.belt.1 < 0.05 && r.belt.2 > 8e3 && e.on() && e.chain().harm().0 == 0);
    e.run(70.0);
    show(&e, "a good minute on");
    assert!(e.reading().motor.3 && !e.on());
}

/// A chain that ran dry until it is 1.2 % longer and was never taken up jumps at its everyday work. Taken up it holds there, and jumps when a stick falls in; with
/// a tensioner on its slack side it holds then too.
#[test]
fn a_worn_slack_chain_jumps() {
    let worn = |mend: fn(&mut Elevator)| {
        let mut e = working();
        e.bridge();
        e.oil();
        while e.chain().stretch().0 < 0.012 {
            e.chain.runs(RadiansPerSecond::new(30.0), Newtons::new(2_000.0), Seconds::new(18_000.0));
        }
        mend(&mut e);
        e.run(5.0);
        show(&e, "worn");
        let runs = e.chain().harm().0;
        e.jam();
        e.run(3.0);
        show(&e, "and jammed");
        (runs, e.chain().harm().0 - runs)
    };
    assert!(worn(|_| {}).0 > 3);
    let (runs, jams) = worn(Elevator::take_up);
    assert!(runs == 0 && jams > 3);
    assert_eq!(worn(|e| _ = e.tension()), (0, 0));
}

/// Stopped full and started again with a cracked link, its chain snaps. Its backstop holds the leg's grain; without it the leg runs back into the boot.
#[test]
fn a_cracked_link_snaps_and_the_backstop_holds_the_load() {
    let snapped = |backstop: bool| {
        let mut e = working();
        e.switch();
        e.feed(-80.0);
        e.run(3.0);
        let held = e.reading().grain.1;
        e.crack();
        if !backstop {
            e.fit_backstop();
        }
        e.switch();
        e.run(5.0);
        show(&e, "started with a cracked link");
        assert!(e.chain().harm().1);
        e.run(10.0);
        (held, e.reading())
    };
    let (held, r) = snapped(true);
    assert!(r.grain.1 > 0.9 * held && r.belt.1.abs() < 1e-6 && r.stopped);
    let (held, r) = snapped(false);
    assert!(r.grain.1 < 0.1 * held && r.grain.2 > 0.9 * held);
}

/// With its motion switch bridged and its belt jammed, the overload relay cuts the motor off with the lagging at some 200 °C. Taken out too, the pulley rubs on past 290, and the dust in the casing goes off: its panels keep that to
/// a tenth of a bar, and without them it bursts. With a fan drawing its dust off, nothing burns.
#[test]
fn a_leg_with_nothing_left_to_stop_it_blows_up() {
    let tried = |relay: bool, panels: bool, drawn: bool| {
        let mut e = working();
        if !relay {
            e.take_relay();
        }
        if !panels {
            e.panel();
        }
        if drawn {
            e.draw_off();
            e.run(60.0);
        }
        e.bridge();
        e.jam();
        let mut hot = 0.0_f64;
        for _ in 0..180 {
            e.run(1.0);
            hot = hot.max(e.casing().dust().1);
        }
        println!(
            "relay {relay} panels {panels} fan {drawn}: {hot:.0} °C, {:?}, {:?}",
            e.casing().dust(),
            e.casing().blast()
        );
        (hot, e.casing().blast())
    };
    let (hot, blast) = tried(true, true, false);
    assert!(hot < 250.0 && blast.is_none(), "{hot}");
    let (most, burst) = tried(false, true, false).1.unwrap();
    assert!(!burst && (1.0e4..3.0e4).contains(&most), "{most}");
    assert!(tried(false, false, false).1.unwrap().1);
    assert!(tried(false, true, true).1.is_none());
}
