//! The switchyard: an inrush, an arc and a resonance, each by what it does to the parts round it.

use super::{Setting, Yard};

fn yard(detuned: bool) -> Yard {
    let mut y = Yard::new(detuned);
    y.run(20.0);
    y
}

/// Switched on and off at eight moments of the wave: with its relay set low the yard trips on some, held by the second harmonic on none; and what
/// it draws differs from time to time.
#[test]
fn an_inrush_looks_like_a_fault() {
    for (setting, trips) in [(Setting::Low, true), (Setting::Held, false), (Setting::Bolted, false)] {
        let mut y = yard(false);
        y.set(setting);
        y.throw(1);
        let mut peaks = Vec::new();
        let mut tripped = 0;
        for k in 0..8 {
            assert!(!y.throw(0));
            y.run(1.0 + 0.0125 * f64::from(k));
            assert!(y.throw(0));
            y.run(1.5);
            peaks.push(y.reading().inrush);
            if !y.reading().closed[0] {
                tripped += 1;
                y.throw(0);
                y.run(1.0);
                if !y.reading().closed[0] {
                    y.set(Setting::Bolted);
                    y.throw(0);
                    y.run(1.0);
                    y.set(setting);
                }
            }
        }
        println!("{setting:?}: {tripped} trips, peaks {peaks:.1?}, {:.2?}", y.reading());
        assert_eq!(tripped > 0, trips);
        assert!(y.reading().settled);
        let (least, most) = peaks.iter().fold((f64::MAX, 0.0_f64), |(a, b), p| (a.min(*p), b.max(*p)));
        assert!(most > 1.5 * least && most > 5.0);
    }
}

/// A spanner on the bars. By the bolted fault's settings neither sees the arc at once and it burns until the relay has counted; with the maintenance switch on, or
/// the yard's relay set low, it is out in a tenth and leaves a small part.
#[test]
fn an_arc_burns_as_long_as_it_is_let() {
    let burns = |ready: fn(&mut Yard)| {
        let mut y = yard(true);
        ready(&mut y);
        y.drop_spanner();
        y.run(30.0);
        let r = y.reading();
        println!("{:.2} s, {:.0} J/cm², burns to {:.1} m; {:?}", r.arc.2, r.arc.3, r.reach, r.closed);
        assert!(!r.arc.0 && r.settled);
        (r.arc.2, r.arc.3, r.closed)
    };
    let slow = burns(|_| {});
    let quick = burns(|y| assert!(y.maintain()));
    let low = burns(|y| y.set(Setting::Held));
    assert!(slow.0 > 0.4 && quick.0 < 0.02 && low.0 < 0.12);
    assert!(quick.2 == [true, false] && low.2 == [false, true]);
    assert!(slow.1 > 5.0 * low.1 && slow.1 > 60.0);
}

/// All its steps in beside a 300 kW drive, the plain bank resonates near the seventh harmonic: its cans carry more than their 1.3 for good and
/// some are lost. With reactors they carry their share and the board's voltage stays clean.
#[test]
fn a_bank_resonates_with_a_drive() {
    let runs = |detuned: bool| {
        let mut y = Yard::new(detuned);
        (0..3).for_each(|_| assert!(y.push(true) > 0.0));
        let (mut cans, mut dirty) = (0.0_f64, 0.0_f64);
        for _ in 0..30 {
            y.run(10.0);
            cans = cans.max(y.reading().cans);
            dirty = dirty.max(y.reading().board.1);
        }
        let r = y.reading();
        println!("detuned {detuned}: cans {cans:.2}, distortion {dirty:.3}; {r:.2?}");
        assert!(r.settled);
        (cans, dirty, r.bank)
    };
    let (plain, reactors) = (runs(false), runs(true));
    assert!(plain.0 > 1.5 && plain.2.1 > 0 && reactors.0 < 1.3 && reactors.2.1 == 0);
    assert!(plain.1 > 2.0 * reactors.1);
}
