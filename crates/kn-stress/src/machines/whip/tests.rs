//! The hose that comes apart.

use super::*;

/// Laid straight its claws hold whatever the breaker does, and so they do laid with a turn and a half in it while nothing shakes them. At work they come round in some seconds, unless a pin is through them.
#[test]
fn a_twisted_hose_works_its_claws_loose_unless_they_are_pinned() {
    let apart = |rolled: f64, trigger: bool, pinned: bool, seconds: f64| {
        let mut w = Whip::new(false).unwrap();
        (w.rolled, w.trigger, w.pinned) = (rolled, trigger, pinned);
        while w.reading().time < seconds && !w.reading().apart {
            w.step();
        }
        println!("{rolled} turns, at work {trigger}, pinned {pinned}: {:?}", w.reading());
        w.reading().apart.then_some(w.reading().time)
    };
    assert_eq!(apart(0.0, true, false, 5.0), None);
    assert_eq!(apart(1.5, false, false, 5.0), None);
    assert_eq!(apart(1.5, true, true, 5.0), None);
    let after = apart(1.5, true, false, 60.0).unwrap();
    assert!((10.0..50.0).contains(&after), "{after} s");
}

/// Apart at 7 bar it lets out some 11 m³/min and whips: its claw goes at tens of metres a second, some of the cans go over, and shutting the compressor's valve ends it in a second or two.
#[test]
fn an_open_hose_whips_until_its_valve_is_shut() {
    let mut w = Whip::new(false).unwrap();
    w.run(0.5);
    w.knock();
    let mut most = 0.0_f64;
    for _ in 0..8 {
        w.run(1.0);
        most = most.max(w.reading().mouth.0);
        println!("{:?}", w.reading());
    }
    let r = w.reading();
    assert!((7.0..16.0).contains(&r.passes) && (40.0..260.0).contains(&most), "{r:?}");
    assert!((10.0..80.0).contains(&r.fastest.0) && r.down > 0, "{r:?}");
    w.open = false;
    w.run(4.0);
    println!("{:?}", w.reading());
    assert!(w.reading().mouth.2 < 0.1 && w.reading().mouth.0 < 0.5 && w.reading().unsettled == 0);
}

/// A fuse shuts on the open hose within a tenth of a second or two and passes a breaker at work; a sling keeps the claw within its own length of the breaker, though the air still pours out.
#[test]
fn a_fuse_and_a_sling_stop_it() {
    let mut w = Whip::new(false).unwrap();
    (w.fused, w.trigger) = (true, true);
    w.run(2.0);
    assert!(!w.reading().fuse && w.reading().passes > 1.0, "{:?}", w.reading());
    w.knock();
    w.run(1.5);
    println!("fused: {:?}", w.reading());
    assert!(w.reading().fuse && w.reading().passes < 0.6 && w.reading().down < 2);
    let mut w = Whip::new(true).unwrap();
    w.run(0.5);
    w.knock();
    let (mut far, mut pulls) = (0.0_f64, 0.0_f64);
    for _ in 0..1920 {
        w.step();
        let at = w.hose().mouth(w.world()).unwrap().0;
        far = far.max((at - w.world().pose(w.breaker()).unwrap().position).length());
        pulls = pulls.max(w.reading().sling.0);
    }
    println!("slung: {far:.2} m from the breaker, sling {pulls:.0} N, {:?}", w.reading());
    assert!(far < 1.0 && !w.reading().sling.1 && pulls > 20.0);
}
