use super::*;

const MPH: f64 = 0.447_04;
const MILE: f64 = 1_609.344;
/// A 36 in wheel's radius, m.
const WHEEL: f64 = 0.457;
const LOADED: Newtons = Newtons::new(153e3);

/// EN 1993-1-2's Table 3.1 for steel's yield, by straight lines.
fn keeps(hot: Kelvin) -> f64 {
    let c = hot.value() - 273.15;
    let rows =
        [(400.0, 1.0), (500.0, 0.78), (600.0, 0.47), (700.0, 0.23), (800.0, 0.11), (900.0, 0.06), (1_200.0, 0.0)];
    let over = rows.windows(2).find(|w| c < w[1].0).map_or(0.0, |w| {
        let along = ((c - w[0].0) / (w[1].0 - w[0].0)).max(0.0);
        w[0].1 + along * (w[1].1 - w[0].1)
    });
    over.max(1e-3)
}

/// Runs `b` `miles` at `mph` in `air`, a second at a time, until it is burnt off or there; how far it went, miles.
fn run(b: &mut Bearing, (miles, mph): (f64, f64), air: Kelvin) -> f64 {
    let (speed, mut gone) = (mph * MPH, 0.0);
    while gone < miles && b.state() != State::Burnt {
        let spin = RadiansPerSecond::new(speed / WHEEL);
        b.step((LOADED, spin), (air, MetersPerSecond::new(speed)), keeps, Seconds::new(1.0));
        gone += speed / MILE;
    }
    gone
}

/// How much warmer than the air its cup is, K.
fn over(b: &Bearing, air: Kelvin) -> f64 {
    b.temperatures()[0].value() - air.value()
}

/// The rig's four bearings each took 200, 310 and 410 W under 26 kN at 280, 420 and 560 rpm, and 290, 400 and 530 W under 153 kN, and stood 21 to 53 K over
/// the room's air in 6 m/s of wind.
#[test]
fn a_sound_one_drags_and_warms_as_on_the_rig() {
    let air = Kelvin::new(293.15).unwrap();
    let cases = [
        (26e3, 280.0, 200.0, 20.8),
        (26e3, 420.0, 310.0, 30.7),
        (26e3, 560.0, 410.0, 42.6),
        (153e3, 280.0, 290.0, 28.4),
        (153e3, 420.0, 400.0, 36.3),
        (153e3, 560.0, 530.0, 53.1),
    ];
    for (load, rpm, watts, warm) in cases {
        let mut b = Bearing::new(Journal::CLASS_F, air);
        let (load, spin) = (Newtons::new(load), RadiansPerSecond::new(rpm * core::f64::consts::TAU / 60.0));
        for _ in 0..40_000 {
            b.step((load, spin), (air, MetersPerSecond::new(6.0)), keeps, Seconds::new(1.0));
        }
        let (takes, stands) = (b.drag(load).value() * spin.value(), over(&b, air));
        println!("{rpm} rpm, {:.0} kN: {takes:.0} W of {watts}, {stands:.1} K of {warm}", load.value() / 1e3);
        assert!((takes / watts - 1.0).abs() < 0.12 && (stands / warm - 1.0).abs() < 0.15, "{takes} {stands}");
    }
}

/// The wagon that derailed at East Palestine on 3 February 2023 passed eleven hot box detectors (FRA, *Accident Investigation Summary Report HQ-2023-1813*,
/// 2024): its first nine readings, of a bearing as good as sound, come out of the rig's numbers within 11 °F on the mean speeds between them. The last two set what a failing one drags. That it then
/// seizes within a mile of the last, and its journal burns off in the 60 to 135 s that tests gave, does not: the axle broke 0.3 miles on.
#[test]
fn the_bearing_at_east_palestine_reads_as_its_detectors_did() {
    let air = Kelvin::new(271.0).unwrap();
    let degree = 5.0 / 9.0;
    let mut b = Bearing::new(Journal::CLASS_F, air);
    // Miles since the last detector, the mean speed over them and the reading, °F over the air. What came before the first, and across the two changes of milepost, is not in
    // the report: 30, 10 and 18 miles by the clock.
    let legs = [
        (30.0, 44.0, 44.0),
        (21.6, 38.0, 41.0),
        (18.4, 44.0, 40.0),
        (21.15, 40.0, 43.0),
        (12.35, 13.0, 25.0),
        (10.0, 15.0, 21.0),
        (14.9, 20.0, 27.0),
        (20.6, 35.0, 43.0),
        (18.0, 32.0, 38.0),
        (10.79, 25.0, 103.0),
        (19.21, 29.5, 253.0),
    ];
    let mut squares = 0.0;
    for (i, (miles, mph, read)) in legs.into_iter().enumerate() {
        if i == 9 {
            b.hurt();
        }
        run(&mut b, (miles, mph), air);
        let shows = over(&b, air) / degree;
        println!("{}: {shows:.0} °F of {read}", i + 1);
        if i > 0 && i < 9 {
            assert!((shows - read).abs() < 11.0, "{shows} {read}");
            squares += (shows - read) * (shows - read) / 8.0;
        }
        assert!(i < 9 || (shows / read - 1.0).abs() < 0.1, "{shows} {read}");
    }
    assert!(squares.sqrt() < 7.0, "{squares}");
    assert_eq!(b.state(), State::Failing);
    let mut on = 0.0;
    while b.state() == State::Failing {
        on += run(&mut b, (0.01, 44.0), air);
    }
    let burns = run(&mut b, (10.0, 44.0), air) * MILE / (44.0 * MPH);
    println!("seizes {on:.2} miles on, burnt off {burns:.0} s later at {:.0} K", b.temperatures()[1].value());
    assert!(on < 1.0 && (60.0..135.0).contains(&burns), "{on} {burns}");
    assert_eq!(b.state(), State::Burnt);
}
