//! The splitter at work.

use super::{Splitter, Wooden};

/// The splitter running, `wooden` on it and its ram on the way.
fn at(wooden: Wooden) -> Splitter {
    let mut s = Splitter::new().unwrap();
    s.switch();
    s.run(2.0);
    assert!(s.lay(wooden));
    s.push_lever(1.0);
    s
}

/// Its ram runs out on both gears at some 0.1 m/s, a clear log takes some 20 to 30 kN that both gears have, and one with a knot three times
/// that, where the large gear is let go and the ram creeps on through on the small one. The motor never has much more than its load.
#[test]
fn it_splits_what_it_is_made_for() {
    for (wooden, least, most, lets) in
        [(Wooden::Beech, 14.0, 24.0, false), (Wooden::Spruce, 25.0, 40.0, true), (Wooden::Knot, 60.0, 90.0, true)]
    {
        let mut s = at(wooden);
        let (mut let_go, mut slowest, mut amps) = (false, f64::MAX, 0.0_f64);
        while s.reading().time < 14.0 && !s.reading().split {
            s.step();
            let r = s.reading();
            let_go |= r.oil.2;
            amps = amps.max(r.motor.1);
            if r.ram.2 > 5.0 && !r.split {
                slowest = slowest.min(r.ram.1);
            }
        }
        let r = s.reading();
        println!("{wooden:?}: {:.0} kN, slowest {:.3} m/s, up to {amps:.1} A, {r:.2?}", r.most, slowest);
        assert!(r.split && r.settled && (least..most).contains(&r.most) && let_go == lets, "{wooden:?} {r:?}");
        assert!(amps < 16.0, "{amps} A");
    }
}

/// The fork stops it: the relief valve blows at 200 bar and 157 kN, the motor on its rated load. With the unloading valve stuck, both
/// gears at that pressure ask for more than three times that: the motor stalls and its relay takes it off.
#[test]
fn a_fork_stops_it_and_a_stuck_valve_stalls_its_motor() {
    let mut s = at(Wooden::Fork);
    s.run(8.0);
    let r = s.reading();
    println!("stopped: {r:.2?}");
    assert!(!r.split && r.oil.0 > 198.0 && r.ram.1.abs() < 1e-3 && r.motor.0 > 1_440.0 && !r.motor.3, "{r:?}");
    let mut s = at(Wooden::Fork);
    assert!(s.stick());
    s.run(8.0);
    let r = s.reading();
    println!("stalled: {r:.2?}");
    assert!(!r.split && r.motor.0 < 400.0 && r.motor.1 > 40.0);
    s.run(20.0);
    assert!(s.reading().motor.3 && !s.on(), "{:?}", s.reading());
}

/// Its lever takes the ram back, faster than out by the rod's room, and the next log goes on only once the wedge is clear.
#[test]
fn it_goes_back_for_the_next_log() {
    let mut s = at(Wooden::Beech);
    s.run(6.0);
    assert!(s.reading().split && !s.lay(Wooden::Spruce));
    s.push_lever(-1.0);
    s.run(0.8);
    println!("{:.2?}", s.reading().ram);
    assert!(s.reading().ram.1 < -0.11);
    s.run(6.0);
    s.push_lever(0.0);
    assert!(s.lay(Wooden::Spruce) && s.reading().done == 1);
}
